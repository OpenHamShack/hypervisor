//! The IC-9700's board: the RZ/A1H with the radio's parts on its pins,
//! buses and external chip selects. The hypervisor drives a `Board` where
//! it would drive a bare `rza1::Soc`: every trapped access goes through
//! `read` and `write`, every timer event through `run_due`.
//!
//! Wiring (icom-docs' peripheral map and the IC-9700 notes; QEMU's trace
//! for what the firmware does with each):
//!
//! - CS1 0x04000000: the FPGA's register window (`fpga`); CS2 0x08000000:
//!   the CPLD (`cpld`), whose +0xa bit 1 is the DV DSP's request line;
//! - SCIF4: the front unit (`frontpanel`), async;
//!   P5_6 / FRES holds its MCU in reset when low (SM MAIN sheet 1);
//! - SCIF3: the sub CPU (`subcpu`), clocked synchronous with main as clock
//!   master, and its handshake lines P0_5 (ours, ready), P5_5 (main's,
//!   request), P5_4 (ours, reply waits), P5_3 (main's, send now);
//! - P5_10: SCRES, the sub CPU's (IC311) NRST (SM10-1/2: R173 10 kOhm
//!   pull-up to the main 3.3V branch, D171 from main RES1). Input/undriven
//!   or output high releases it; output low asserts it. 4 Dec 2026's
//!   P5_6 wiring was wrong -- see notes/ic9700-subreset.md's correction;
//! - P5_6: FRES, the front unit's (RL78) reset via J9301/6 (SM10-1/4/17),
//!   not the sub's; its 10 ms low/release/30 ms wait/SCIF4 sequence is the
//!   front's startup. Connected to `FrontPanel::set_reset`;
//! - RSPI0: the DV DSP (`dvdsp`);
//! - SCIF6 RXD/SCK: FPGA DD_DIN/DD_CLK (MAIN sheets 1/13, 12/13);
//!   the FPGA supplies raw GMSK decisions; main does framing/FEC/CRC;
//! - SPIBSC1: IC331, 16 MiB S25FL127S, through the CPLD's bus routing;
//!   at boot the CPU starts one READ and the CPLD streams the data into the
//!   FPGA; E1.50's updater reads, erases and programs it (READ/PP/SE).
//!   `attach_ic331` takes ownership of AUXF 0 (notes/ic9700-ic331.md);
//! - RIIC0: the settings EEPROMs, also bit-banged on P1_0 (SCL) and P1_1
//!   (SDA) for the boot-time reads (`eeprom`, parts::bitbang_i2c);
//! - RIIC1: the RX-8803 RTC at 0x32, its 1 Hz /INT on IRQ4 (the firmware
//!   polls IRQRR for it, falling edge);
//! - RIIC2/3: no fitted targets. The PCM1681 audio DAC is strapped for
//!   parallel control, not I2C; see notes/ic9700-i2c-devices.md;
//! - SCIF0: CI-V through USB (A) (no echo), with busy-sense UDBSY on P4_8
//!   and IRQ0; SCIF2: CI-V [REMOTE], a single wire (echo), CBSY on P3_0 and
//!   IRQ2. SCIF0 uses `civ_*`; SCIF2/5 use `serial_*`;
//! - POWER (PWRK): P1_5 and IRQ5, active low (`Lines`, `apply_lines`);
//! - P2_9 (SSIWS0): the FPGA's 96 kHz frame clock, whose edges the audio
//!   bring-up counts before it starts its streams;
//! - SSIF0, 1, 3, 4 and 5: the FPGA's audio (`audio`), the receivers'
//!   audio in and modulation out; the FPGA's +0x738 gates each receiver
//!   to the speaker, and the firmware's AF levels (`crate::AF_LEVELS`)
//!   set its gain;
//! - the live receiver (`rf_*`): rf_bridge.py's stream (parts::rflink)
//!   into MAIN's audio;
//! - port 10: the DMA-driven serial bus to the FPGA and the shift
//!   registers (DMA ch10 into PSR10). Its words are taken and dropped;
//! - ETHER's MDC/MDIO: the LAN8710AI PHY (IC1901, parts::lan8710) at
//!   address 0, its nRST (LAN_RSTL) on P9_0. No cable: the link is down,
//!   as the firmware's 20 ms poll of BMSR then finds every time.
//!
//! Pins the board holds high, from what the firmware reads in QEMU: P1_5
//! (PWRK, key up), P3_0 (CBSY) and P4_8 (UDBSY) idle, P4_11 (supply good:
//! the power-on handler wants it high). P0_5, P5_4 and P1_0/P1_1 follow
//! the parts that drive them.
//!
//! FPGA noise sensing uses a relative-level quieting approximation; firmware
//! still owns SQL, busy and audio gates. Scope and
//! relative signal readings follow the shared SDR chain (receive.rs).

use crate::audio::{self, FpgaAudio};
use crate::cpld::{self, Cpld};
use crate::dvdsp::DvDsp;
use crate::eeprom::{self, Eeproms};
use crate::fpctl::{Lines, Panel};
use crate::fpga::{self, Fpga};
use crate::frontpanel::{self, FrontPanel};
use crate::subcpu::SubCpu;
use hv_core::i2c::I2cTarget;
use hv_core::mdio::MdioTarget;
use hv_core::mmio::{Ctx, GuestMem};
use parts::bitbang_i2c::BitBangI2c;
use parts::rflink::RfLink;
pub use crate::receive::Receive as RfInto;
use parts::lan8710::{self, Lan8710};
use parts::smi::Phy;
use parts::rx8803::Rx8803;
use rza1::fifo::Fifo;
use rza1::scif::LINE_DEPTH;
use rza1::spi::SpiTarget;
use rza1::ssif::SsifPeer;
use rza1::{Peers, Soc, map};

#[cfg(feature = "txprotect-test")]
#[path = "txprotect_probe.rs"]
pub mod txprotect_probe;
#[cfg(feature = "txfixtures")]
#[path = "txfixtures.rs"]
pub mod txfixtures;

pub const CIV_SCIF: usize = 0;
pub const REMOTE_SCIF: usize = 2;
pub const SUBCPU_SCIF: usize = 3;
pub const FRONT_SCIF: usize = 4;
pub const RTC_RIIC: usize = 1;
pub const DVDSP_RSPI: usize = 0;
pub const AUX_IC331: usize = 0;
pub const IC331_SIZE: usize = 16 << 20;
/// Independent of IC181's optional BPNV experiment; IC331's status has
/// not been measured. The update driver writes SR1/CR1 = 0/0.
pub const IC331_PART: rza1::spibsc::FlashPart = rza1::spibsc::FlashPart::S25FL127S;

pub const CS1_BASE: u32 = 0x0400_0000;
pub const CS2_BASE: u32 = 0x0800_0000;

/// Unit versions 9700E150 checks at power-up (its update file's header):
/// FPGA 3.27, DV DSP 3.62, the sub CPU's region string 2.10-E00.
pub const FPGA_VERSION: &str = "3.27";
pub const DVDSP_VERSION: &str = "3.62-000";
pub const SUBCPU_REGION: &str = "2.10-E00";
/// V: E1.50 SUB identity builder at 0x08003f04; MAIN displays this second
/// field (0x20093d10), separately from the update identity above.
pub const SUBCPU_VERSION: &str = "1.00-E00";

/// The identification matrix (`SubCpu::set_id_matrix`) of a European
/// IC-9700 (EUR, #13): the diodes the service manual's parts list fits
/// to that version (SM 5-1 and 10-2, decoded in notes/ic9700-lowbits.md),
/// read the way the SUB reports them. It selects MAIN's EUR band plan
/// and, from blank, English menus. The default for an E release: an E
/// update is one file for every export version (USA, EUR, ...), so it
/// cannot say which, and EUR is the IC-7610's default too, read there
/// from a real radio (ic7610::board::EUR_VERSION_STRAPS). A J release's
/// radio is
/// Japanese, whose diodes the manual does not give, so it keeps none,
/// which J and E releases alike take for Japan.
pub const EUR_ID_MATRIX: [u8; 3] = [0xe9, 0x5f, 0x01];
/// MAIN's copy of the matrix, logical EEPROM address: three bytes and a
/// cleared fourth, rewritten when the SUB's answer differs (icom-docs
/// ic9700/eeprom.md, "destination record").
pub const ID_MATRIX_IN_EEPROM: u32 = 0x3fc81;
/// The settings signature, logical, written by the firmware once it has
/// set the EEPROM up (crate::eeprom's module comment).
const SETTINGS_SIGNATURE: u32 = 0x3fcc0;

/// The ID matrix for a radio with EEPROM `e`, running a release whose
/// SUB region is `sub_region`. A new radio (the firmware has not yet
/// written its settings signature) is the release's own: Japanese for a
/// J release ("2.10-J00"), EUR otherwise. A radio in use keeps the matrix
/// its MAIN recorded, so its version never changes under its settings:
/// MAIN resets the settings when the band plan changes. That keeps every
/// IC-9700 started before 30 Dec 2026 as it was, Japanese menus and all.
pub fn id_matrix_for(e: &mut eeprom::Eeproms, sub_region: &str) -> [u8; 3] {
    let mut at = |l: u32| {
        let (dev, word) = eeprom::locate(l);
        eeprom::half_at(e, dev).contents()[usize::from(word)]
    };
    let first = at(SETTINGS_SIGNATURE);
    let used = (1..16).any(|i| at(SETTINGS_SIGNATURE + i) != first);
    let record = [0, 1, 2, 3].map(|i| at(ID_MATRIX_IN_EEPROM + i));
    match record {
        [a, b, c, 0] if used => [a, b, c],
        _ if sub_region.ends_with("-J00") => [0; 3],
        _ => EUR_ID_MATRIX,
    }
}

/// Optional AUXF slot 1: original host metadata, not an Icom flash device.
/// `IHV97VER`, eight internal DSP version bytes, four FPGA version bytes,
/// optionally eight expected SUB region bytes (from the verified Main).
/// The release runner derives these from a seal-checked container header.
/// Known receive cohorts: E1.32 3.51/3.25 and 1.40+ 3.62/3.27.
fn release_peer_versions(aux: &[&'static [u8]]) -> Option<(&'static str, &'static str, &'static str)> {
    let raw = *aux.get(1)?;
    let bytes = raw.get(..20)?;
    if &bytes[..8] != b"IHV97VER" { return None; }
    let dsp = core::str::from_utf8(&bytes[8..16]).ok()?;
    let fpga = core::str::from_utf8(&bytes[16..20]).ok()?;
    // J releases omit the SUB payload, but their Main version table requires
    // 2.10-J00 (J1.44 ROM 20068888; J1.50 ROM 20069b38).
    let sub = if raw.get(20..28) == Some(b"2.10-J00".as_slice()) { "2.10-J00" } else { SUBCPU_REGION };
    match (dsp, fpga) {
        ("3.51-000", "3.25") | ("3.62-000", "3.27") => Some((dsp, fpga, sub)),
        _ => None,
    }
}

/// Also P0_5 and P5_4, the sub CPU's lines at rest (ready, no reply), so a
/// GPIO reset leaves them as the part would.
pub const IDLE_HIGH: [(usize, u16); 5] = [(0, 1 << 5), (1, 1 << 5), (3, 1 << 0), (4, 1 << 8 | 1 << 11), (5, 1 << 4)];
pub const WORD_SELECT: [(usize, u16); 1] = [(2, 1 << 9)];
/// PWRK: P1_5 and IRQ5.
const PWRK: (usize, u32, u32) = (1, 5, 5);
/// The RTC's /INT.
const RTC_IRQ: u32 = 4;
/// The PHY's nRST, LAN_RSTL (service manual: CPU pin L9, P9_0). The
/// firmware pulses it low for 100 us before its first MDIO frame.
const PHY_RESET: (u8, u8) = (9, 0);
/// USB (A)'s activity line.
const CIV_IRQ: u32 = 0;

const SCIF_SPAN: u32 = map::SCIF_COUNT * map::SCIF_STRIDE;
/// Port 5's pin levels, where the sub CPU's reply line is read.
const PPR5: u32 = map::GPIO_BASE + 0x200 + 5 * 4;

/// SCIF3's pins, P5_2 SCK3, P5_3 TxD3 and P5_4 RxD3, are each port 5's
/// 5th alternative function (R01UH0403 Table 54.x, P5 row: 1st TXOUT2x/
/// TXOUT1P (LVDS), 2nd LCD1, 3rd LCD0, 4th DV1, 5th SCIF3). Stock E1.50
/// selects it with PMC5, PFCAE5 and PIPC5 together: 0x0317/0x0117/0x0317
/// idle and bit 3 added in all three while it sends (~/.config/ohs/regcat/
/// main-qemu/registers.csv; notes/ic9700-reference/subcpu-link.md, M
/// `20104038`).
const SUB_ALT: u8 = 5;

/// Which of SCIF3's pins the SCIF owns. Until 15 Dec 2026 hv delivered
/// SCIF3's bytes to the SUB whatever the pin mux said, and the SUB saw
/// P5_3's port latch even while the pin was TxD3: a driver that set only
/// PMC5 (the 1st alternative, an LVDS output, on silicon), or switched
/// P5_3 with TE on, worked here and not on the radio
/// (memory: ohs-sub-stall-pinorder).
#[derive(Clone, Copy)]
struct SubMux { sck: bool, txd: bool, rxd: bool }

impl SubMux {
    fn of(g: &rza1::gpio::Gpio) -> SubMux {
        use rza1::gpio::PinMode;
        // Direction from the function (PIPC 1), or PM agreeing with it.
        let owns = |bit, out| matches!(g.pin_mode(5, bit),
            PinMode::Alt { n: SUB_ALT, direct, output } if direct || output == out);
        SubMux { sck: owns(2, true), txd: owns(3, true), rxd: owns(4, false) }
    }
    /// MAIN's bytes reach the SUB: its clock and its data are both out.
    fn tx(self) -> bool { self.sck && self.txd }
    /// The SUB's reply reaches MAIN's receiver.
    fn rx(self) -> bool { self.sck && self.rxd }
}

/// P5_3 as the SUB's PB5 sees it: the port latch while the port drives it,
/// TxD3's level (mark, last MSB, or SCSPTR's SPB2DT with TE clear) while
/// SCIF3 does, and released (R-pulled high, as hv takes every undriven pin)
/// otherwise. Stock switches it with TE clear and SPTR = 3, so the level
/// stays high across both switches; a switch with TE set, or from a low
/// latch, is an edge the SUB sees.
fn sub_p53(g: &rza1::gpio::Gpio, s: &rza1::scif::Scif) -> bool {
    use rza1::gpio::PinMode;
    match g.pin_mode(5, 3) {
        PinMode::Port { output: true } => g.out_level(5) & (1 << 3) != 0,
        PinMode::Alt { n: SUB_ALT, direct, output } if direct || output => s.txd_pin().unwrap_or(true),
        _ => true,
    }
}

/// Whether a GPIO write at `offset` is to one of port 5's registers (any
/// group: P, PSR, PM, PMC, PFC, PFCE, PFCAE, PIPC ...), which can move the
/// SUB link's pins or their owner.
fn port5_register(offset: u32) -> bool {
    offset < map::GPIO_SIZE && offset & 0xff == 5 * 4
}

/// The radio's parts, which the SoC borrows per access.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Parts {
    pub fp: FrontPanel,
    pub sub: SubCpu,
    pub dsp: DvDsp,
    pub fpga: Fpga,
    pub cpld: Cpld,
    pub eeprom: Eeproms,
    pub i2c_pins: BitBangI2c,
    pub rtc: Rx8803,
    pub lines: Lines,
    pub audio: FpgaAudio,
    pub phy: Phy<Lan8710>,
}

/// GPIO pin `c`, mid-burst: the one case `Board::pins` would otherwise
/// drain only once the whole DMA job (or the tick) is over. Port 10 is
/// the only GPIO-targeted DMA channel this board has (ch10, the CPLD
/// serial DAC's waveforms); every other pin a DMA burst could in
/// principle move is left for the ordinary post-access `pins()` drain,
/// same as before this existed.
fn gpio_dma_pin(cpld: &mut Cpld, c: rza1::gpio::PinChange) {
    if c.port == 10 {
        cpld.serial.pin(c.bit, c.high);
    }
}

// Kept for callers lending serial/I2C peers directly (e.g. firmware update).
impl Peers for Parts {
    fn observe_dma_write(&mut self, addr: u32, size: u8, values: &[u32]) {
        #[cfg(feature = "tx-path")]
        for &value in values { crate::tx_path::store(addr, size, value, 0); }
        #[cfg(any(feature = "tx-trace", feature = "dstargate"))]
        trace_dma(addr, size, values);
        let off = addr.wrapping_sub(CS1_BASE);
        if !cfg!(feature = "tx-trace") && off < fpga::SIZE { fpga::observe_dma(&mut self.fpga.tx, off, size, values); }
    }
    fn i2c(&mut self, ch: usize) -> Option<&mut dyn I2cTarget> {
        match ch {
            eeprom::RIIC_CHANNEL => Some(&mut self.eeprom),
            RTC_RIIC => Some(&mut self.rtc),
            _ => None,
        }
    }
    fn spi(&mut self, ch: usize) -> Option<&mut dyn SpiTarget> {
        (ch == DVDSP_RSPI).then_some(&mut self.dsp as &mut dyn SpiTarget)
    }
    fn mdio(&mut self) -> Option<&mut dyn MdioTarget> { Some(&mut self.phy) }
    fn ssif(&mut self) -> Option<&mut dyn SsifPeer> { Some(&mut self.audio) }
    fn wants_gpio_drain(&self) -> bool { true }
    fn gpio_dma_change(&mut self, c: rza1::gpio::PinChange) { gpio_dma_pin(&mut self.cpld, c); }
}

struct Buses<'a> {
    fpga_audit: &'a mut tx_guard::GuestTxObserver,
    eeprom: &'a mut Eeproms,
    rtc: &'a mut Rx8803,
    dsp: &'a mut DvDsp,
    audio: &'a mut FpgaAudio,
    phy: &'a mut Phy<Lan8710>,
    cpld: &'a mut Cpld,
}
impl Peers for Buses<'_> {
    fn observe_dma_write(&mut self, addr: u32, size: u8, values: &[u32]) {
        #[cfg(any(feature = "tx-trace", feature = "dstargate"))]
        trace_dma(addr, size, values);
        let off = addr.wrapping_sub(CS1_BASE);
        if !cfg!(feature = "tx-trace") && off < fpga::SIZE { fpga::observe_dma(self.fpga_audit, off, size, values); }
    }
    fn i2c(&mut self, ch: usize) -> Option<&mut dyn I2cTarget> {
        match ch {
            eeprom::RIIC_CHANNEL => Some(self.eeprom),
            RTC_RIIC => Some(self.rtc),
            _ => None,
        }
    }
    fn spi(&mut self, ch: usize) -> Option<&mut dyn SpiTarget> {
        (ch == DVDSP_RSPI).then_some(self.dsp as &mut dyn SpiTarget)
    }
    fn mdio(&mut self) -> Option<&mut dyn MdioTarget> {
        Some(self.phy)

    }

    fn ssif(&mut self) -> Option<&mut dyn SsifPeer> {
        Some(self.audio)
    }

    // The DMAC's own channel 10 (E1.50's FUN_2010d... CPLD waveform
    // writer) moves more port-10 edges in one burst than the pin-change
    // queue holds (crates/rza1/src/gpio.rs's QUEUE); without this the
    // leading edges were silently lost and the G9 reference carried the
    // tail as an unexplained short word (notes/ic9700-reference/cold-boot-
    // values.md, the +67.6 ms row, corrected alongside this).
    fn wants_gpio_drain(&self) -> bool { true }
    fn gpio_dma_change(&mut self, c: rza1::gpio::PinChange) { gpio_dma_pin(self.cpld, c); }
}

/// How often the firmware's AF levels are read for the speaker: a knob
/// turned by hand changes it no faster than this matters.
const AF_POLL_NS: u64 = 10_000_000;

/// DMA sees the FPGA's read-only sweep SRAM as well as ordinary guest RAM.
struct ScopeMem<'a> {
    ram: &'a mut dyn GuestMem,
    scopes: &'a mut [fpga::Scope; 2],
    #[cfg(feature = "fpga-real")]
    real_r2: &'a [u8; 0x800],
}
impl GuestMem for ScopeMem<'_> {
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
        #[cfg(feature = "fpga-real")]
        if crate::fpga_real::read_r2(self.real_r2, addr.wrapping_sub(CS1_BASE), out) { return Ok(()); }
        if fpga::dma_read_scopes(self.scopes, addr.wrapping_sub(CS1_BASE), out) { Ok(()) }
        else { self.ram.read(addr, out) }
    }
    fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> { self.ram.write(addr, data) }
    fn copy(&mut self, dst: u32, src: u32, len: usize, buf: &mut [u8]) -> Result<(), ()> {
        if (0x840..0xe1c).contains(&src.wrapping_sub(CS1_BASE)) {
            self.read(src, &mut buf[..len])?;
            self.write(dst, &buf[..len])
        } else { self.ram.copy(dst, src, len, buf) }
    }
    // The sweep SRAM is the FPGA, not RAM: the DMAC's classifier must not
    // pace the scope stream as a memory fill, and a probe read here would be
    // counted as a byte the firmware fetched (sdr.rs expects exactly the
    // rows' 476).
    fn is_memory(&mut self, addr: u32) -> bool {
        !(0x840..0xe1c).contains(&addr.wrapping_sub(CS1_BASE)) && self.ram.is_memory(addr)
    }
}
impl Parts {
    fn bus<'a>(&'a mut self, ram: &'a mut dyn GuestMem) -> (ScopeMem<'a>, Buses<'a>) {
        (ScopeMem { ram, scopes: &mut self.fpga.scopes,
            #[cfg(feature = "fpga-real")]
            real_r2: &self.fpga.real.dsp.hw.r2,
        }, Buses {
            fpga_audit: &mut self.fpga.tx,
            eeprom: &mut self.eeprom, rtc: &mut self.rtc, dsp: &mut self.dsp, audio: &mut self.audio, phy: &mut self.phy,
            cpld: &mut self.cpld,
        })
    }
}

/// What the links have carried, for the run's report.
#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct LinkStats {
    pub fp_from_cpu: u64,
    pub fp_to_cpu: u64,
    /// The front unit's identify answered.
    pub fp_booted_ns: Option<u64>,
    pub sub_from_cpu: u64,
    pub sub_to_cpu: u64,
    /// The sub CPU's first reply handed over (main then fills its version
    /// slots).
    pub sub_reply_ns: Option<u64>,
    /// The FPGA configured, and its identity read.
    pub fpga_config_ns: Option<u64>,
    pub fpga_ident_ns: Option<u64>,
    pub civ_from_cpu: u64,
    pub civ_to_cpu: u64,
    pub civ_lost: u64,
    pub port10_words: u64,
    pub i2c_bitbang_bytes: u32,
    /// MDIO frames the PHY answered: reads, writes.
    pub mdio_frames: (u32, u32),
    /// Guest time of the first and the last byte on the bit-banged bus:
    /// the boot's EEPROM reads, the stretch the board spends most of its
    /// early traps on.
    pub i2c_bitbang_ns: Option<(u64, u64)>,
    /// GPIO accesses answered by `fast_access`.
    pub gpio_short: u64,
    /// The sub CPU's first transactions (subcpu.rs `log`), copied at each
    /// timer event for the report.
    pub sub_log: [(u32, u8, u8); 24],
    /// SCIF3 bytes (and receive-only clocks) that never reached the SUB,
    /// or SUB reply bytes that never reached MAIN, because P5_2/P5_3/P5_4
    /// were not in SCIF3's function (`SubMux`).
    pub sub_unmuxed: u64,
    /// FPGA +0x738 (the audio gates) writes.
    pub audio_gate_writes: u32,
}

const CIV_BYTES: usize = 512;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 4))]
pub struct Board {
    pub soc: Soc,
    pub parts: Parts,
    pub stats: LinkStats,
    #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub sub_link_probe: crate::subcpu_probe::Probe,
    // Host ingress is rebound to a fresh, fail-closed session.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    civ_guard: tx_guard::CivStream,
    #[cfg(feature = "guest-ohs")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    console_control: crate::tx_capture::ConsoleControl,
    civ_in: Fifo<CIV_BYTES>,
    civ_out: Fifo<CIV_BYTES>,
    pub serial: [crate::serial::Wire; 2],
    applied: Lines,
    /// The levels last put on the sub CPU's and the RTC's lines.
    sub_pins: (bool, bool),
    /// P5_3 as the SUB last saw it (`sub_p53`).
    sub_p53: bool,
    rtc_int: bool, #[cfg(feature="usb-gps")] pub gps: crate::gps::DataGps,
    /// The live receiver (rf_bridge.py's stream), and when the AF levels
    /// are next read.
    pub rf: RfLink<4096>,
    af_poll_ns: u64,
    /// guest-ohs: the speaker's AF levels come from Icom's RAM while E1.50
    /// runs (it has configured the FPGA). Once the hand-over hook takes
    /// the CPU, the FPGA and the receive chain keep Icom's last settings,
    /// as on a real IC-9700 whose speaker carried the station on after the
    /// hand-over (2 Dec 2026), until the guest commits its own (+0x7b4 at
    /// +0x73c). A guest started directly uses its own from the start.
    #[cfg(feature = "guest-ohs")]
    icom_af: bool,
    /// cold-power (src/cold.rs): what PWRS switches, the FPGA's timed
    /// configuration, the DV DSP's self-boot and SDRAM refresh across a WDT.
    #[cfg(feature = "cold-power")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub cold: crate::cold::ColdPower,
}

/// P2_2, PWRS: the switched 14 V, 5 V, FPGA, DSP-I/O and display rails.
#[cfg(feature = "cold-power")]
const PWRS: (u8, u8) = (2, 2);
/// P5_7, SDPWS: the SD slot's VDD through Q1052/Q1051, on when high.
#[cfg(feature = "cold-power")]
const SDPWS: (u8, u8) = (5, 7);
/// P4_11, PDV: the supply-good detector, and IRQ3 with it.
#[cfg(feature = "cold-power")]
const PDV: (u8, u8) = (4, 11);
/// CS3 SDRAM, 8 MiB (board map).
#[cfg(feature = "cold-power")]
const SDRAM: (u32, u32) = (0x0c00_0000, 0x0080_0000);

/// SDRAM left unrefreshed past `cold::SDRAM_RETAIN_NS`: every word reads
/// 0xdeadbeef, so code that trusted it after a WDT shows at once.
#[cfg(feature = "cold-power")]
fn sdram_lost(mem: &mut dyn GuestMem) {
    let mut chunk = [0u8; 4096];
    for (i, b) in chunk.iter_mut().enumerate() { *b = 0xdead_beef_u32.to_le_bytes()[i & 3]; }
    let mut a = SDRAM.0;
    while a < SDRAM.0 + SDRAM.1 {
        let _ = mem.write(a, &chunk);
        a += chunk.len() as u32;
    }
}

impl Board {
    fn sync_receive_routing(&mut self) {
        crate::receiver_words::sync_routing(&mut self.parts);
        #[cfg(feature = "guest-ohs")]
        if !self.icom_af { self.parts.audio.legacy_speaker_levels(); }
    }

    /// Host-only metadata, set at the trap/timer boundary. Never guest RAM.
    pub fn tx_context(&mut self, pc: u32, ns: u64) {
        #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
        { self.sub_link_probe.pc = pc; }
        self.parts.fpga.tx.context(pc, ns);
        self.parts.sub.tx.context(pc, ns);
        self.parts.cpld.serial.tx.context(pc, ns);
        self.parts.audio.tx.context(pc, ns);
    }
    /// Move host evidence across an in-place guest restart; never reset it
    /// with the guest's peripherals or replay first-kind notifications.
    pub fn take_tx_audit(&mut self) -> [tx_guard::GuestTxObserver; 4] {
        [core::mem::take(&mut self.parts.fpga.tx), core::mem::take(&mut self.parts.sub.tx),
         core::mem::take(&mut self.parts.cpld.serial.tx), core::mem::take(&mut self.parts.audio.tx)]
    }
    pub fn restore_tx_audit(&mut self, audit: [tx_guard::GuestTxObserver; 4]) {
        let [fpga, sub, serial, audio] = audit;
        self.parts.fpga.tx = fpga; self.parts.sub.tx = sub;
        self.parts.cpld.serial.tx = serial; self.parts.audio.tx = audio;
    }
    pub fn take_tx_event(&mut self) -> Option<tx_guard::GuestTxEvent> {
        self.parts.fpga.tx.take_event()
            .or_else(|| self.parts.sub.tx.take_event())
            .or_else(|| self.parts.cpld.serial.tx.take_event())
            .or_else(|| self.parts.audio.tx.take_event())
    }
    pub fn tx_count(&self, kind: tx_guard::GuestTxKind) -> u32 {
        [&self.parts.fpga.tx, &self.parts.sub.tx, &self.parts.cpld.serial.tx, &self.parts.audio.tx]
            .iter().map(|o| o.count(kind)).fold(0, u32::saturating_add)
    }
    #[cfg(feature = "snapshot")]
    pub fn snapshot_ready(&self) -> Result<(), &'static str> {
        #[cfg(feature = "dsp-c5517")]
        if self.parts.dsp.native_state().is_some() || self.parts.dsp.native_fault().is_some() {
            return Err("snapshot does not yet serialize the C5517 peer");
        }
        #[cfg(feature = "subcpu-real")]
        if self.parts.lines.sub_inputs != crate::subcpu::Inputs::default() {
            return Err("snapshot requires released sub CPU contacts");
        }
        use crate::frontpanel::{OFF_KEYS, OFF_TOUCH, NO_TOUCH};
        let report = self.parts.fp.report();
        // Front33cf publishes an ADC level in12; keys end at11. Register13
        // remains the touch/calibration-mode echo (44dc), not another key.
        if report[OFF_KEYS..0x12].iter().any(|&b| b != 0)
            || report[OFF_TOUCH - 1] != 0
            || (0..2).any(|n| u16::from_be_bytes([report[OFF_TOUCH + 2*n], report[OFF_TOUCH + 2*n + 1]]) != NO_TOUCH)
            || self.parts.lines.power {
            return Err("snapshot requires released panel controls");
        }
        if self.parts.fpga.audio_gate & 0x202 != 0 {
            return Err("snapshot requires receive state");
        }
        if self.soc.dev.sdhi0.snapshot_has_card() {
            return Err("snapshot does not support attached guest SD media");
        }
        Ok(())
    }

    /// Host CPU-work clock for the periodic MTU3 software-service tick.
    /// At coarse instruction clocks, physical 250 us interrupts can fill
    /// the guest's deferred ISR queue while foreground work holds its lock.
    /// Keep at least the CPU work available at the qualified 8 ns clock
    /// between service ticks. The native clock sweep passes through 12 ns
    /// and overflows at 16 ns; 8 ns leaves headroom for other IRQ producers.
    /// Polling timers, protocol deadlines and the OS clock retain guest ns.
    /// At 8 ns and faster device timing is unchanged. `now_ns` is the guest
    /// time: call it before boot and again whenever the clock changes. It
    /// used to be before boot only, and the PC emulator's speed menu, which
    /// calls it with the tick long since running, aborted the app on
    /// mtu2's stopped-timer assert; retiming carries the count across.
    pub fn set_main_work_clock(&mut self, now_ns: u64, instruction_ns: u32) {
        assert!(instruction_ns != 0);
        self.soc.dev.mtu2.retime_work_clock(now_ns, 3, instruction_ns.max(8), 8);
    }

    /// `eeprom_image`: the four EEPROM halves, 0x50 first (private, packed
    /// into the board image); `unix_time`: the wall clock at guest time 0,
    /// for the RTC; `aux`: optional release peer metadata in slot 1. IC331's
    /// writable AUXF 0 is transferred separately with `attach_ic331`, which
    /// also gives a dsp-c5517 build's C5517 its boot flash. At boot the CPU only starts the
    /// READ whose data the CPLD clocks into the FPGA; E1.50's updater reads
    /// IC331 back (the compare routine at 0x2005c2fc reads SMRDR0 in 256-byte
    /// batches; the 0x2005c324..0x2005c3dc range recorded before IC331 was
    /// modelled lies inside it) and its write stage, 0x2005c42c, compares before rewriting
    /// sectors. Sources: E1.50 disassembly; notes/ic9700-ic331.md.
    /// The unit identities one release's Main checks at power-up, for a
    /// host that runs any official update rather than the two cohorts
    /// `release_peer_versions` admits (the PC emulator, which takes them
    /// from the update's own header). `dsp` is the header's DV DSP field
    /// with the "-000" suffix the status adds, `fpga` its FPGA field,
    /// `sub_region` the SUB CPU's region string ("2.10-J00" for Japanese
    /// builds, which leave that header field empty). Identities only: the
    /// DSP, FPGA and SUB models behave as before, as 3.62/3.27's. Call it
    /// before the guest runs; it replaces the SUB CPU model outright.
    pub fn set_release_units(&mut self, dsp: &str, fpga: &str, sub_region: &str) {
        self.parts.dsp.set_version(dsp);
        self.parts.fpga.set_version(fpga);
        self.parts.sub = SubCpu::new(sub_region, SUBCPU_VERSION);
        let matrix = id_matrix_for(&mut self.parts.eeprom, sub_region);
        self.parts.sub.set_id_matrix(matrix);
    }

    pub fn new(eeprom_image: &[u8], unix_time: i64, aux: &[&'static [u8]]) -> Board {
        let (dsp_version, fpga_version, sub_region) = release_peer_versions(aux)
            .unwrap_or((DVDSP_VERSION, FPGA_VERSION, SUBCPU_REGION));
        let soc = Self::main_soc();
        let mut b = Board {
            soc,
            parts: Parts {
                fp: FrontPanel::new(frontpanel::Config::default()),
                sub: SubCpu::new(sub_region, SUBCPU_VERSION),
                dsp: {
                    let mut dsp = DvDsp::new(dsp_version);
                    dsp.set_reset(true);
                    // No IC331 yet: the native peer reports missing
                    // firmware until attach_ic331 supplies the part.
                    #[cfg(feature = "dsp-c5517")]
                    dsp.firmware(&[]);
                    dsp
                },
                fpga: Fpga::new(fpga_version),
                cpld: Cpld::new(),
                eeprom: eeprom::eeproms(eeprom_image),
                i2c_pins: BitBangI2c::new(),
                rtc: Rx8803::new(0, unix_time),
                lines: Lines::default(),
                audio: FpgaAudio::new(audio::Config::default()),
                // MODE 111 and PHYAD 0: what the firmware writes back to
                // register 18, and the address it uses before it does.
                phy: Lan8710::phy(lan8710::Straps::default()),
            },
            stats: LinkStats::default(),
            #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
            sub_link_probe: crate::subcpu_probe::Probe::default(),
            civ_guard: tx_guard::CivStream::new(),
            #[cfg(feature = "guest-ohs")]
            console_control: crate::tx_capture::ConsoleControl::new(),
            civ_in: Fifo::new(),
            civ_out: Fifo::new(),
            serial: core::array::from_fn(|_| crate::serial::Wire::new()),
            applied: Lines::default(),
            sub_pins: (false, false),
            sub_p53: true,
            rtc_int: false, #[cfg(feature="usb-gps")] gps:crate::gps::DataGps::new(),
            rf: RfLink::new(),
            af_poll_ns: 0,
            #[cfg(feature = "guest-ohs")]
            icom_af: true,
            #[cfg(feature = "cold-power")]
            cold: crate::cold::ColdPower::default(),
        };
        let matrix = id_matrix_for(&mut b.parts.eeprom, sub_region);
        b.parts.sub.set_id_matrix(matrix);
        // The radio as it is at the wall switch: SUB about to leave NRST
        // into its startup gate, the SD slot unpowered until SDPWS.
        #[cfg(feature = "cold-power")]
        { b.parts.sub.cold_gate = true; }
        // The bit-banged bus idles released, and the sub CPU starts ready.
        b.soc.dev.gpio.set_pin(1, 0, true);
        b.soc.dev.gpio.set_pin(1, 1, true);
        b.sub_lines();
        b
    }

    /// Reset domain of MAIN only. No external reset net is asserted here.
    /// Call with the same monotonic device clock before and after reset.
    /// Guest RAM is owned by the caller and is never cleared by this path.
    #[inline(never)]
    pub fn main_watchdog_reset(&mut self) {
        let card = self.soc.dev.sdhi0.eject();
        let mut wdt = core::mem::replace(&mut self.soc.dev.wdt, rza1::wdt::Wdt::new(rza1::map::P0_HZ));
        wdt.reset();
        let mut boot = core::mem::take(&mut self.soc.dev.spibsc0);
        let mut config = core::mem::take(&mut self.soc.dev.spibsc1);
        boot.reset_controller();
        config.reset_controller();
        let mtu3_clock = self.soc.dev.mtu2.work_clock(3);
        self.soc = Self::main_soc();
        self.soc.dev.mtu2.set_work_clock(3, mtu3_clock.0, mtu3_clock.1);
        self.soc.dev.wdt = wdt;
        self.soc.dev.spibsc0 = boot;
        self.soc.dev.spibsc1 = config;
        if let Some(card) = card { self.soc.dev.sdhi0.insert(card); }
        // The reset returns P5_7 to an input: the slot loses VDD with the
        // rest of MAIN's GPIO (INF: Q1052's gate then sits on its pull).
        // The BSC is new, so SDRAM refresh has stopped.
        #[cfg(feature = "cold-power")]
        {
            self.soc.dev.sdhi0.set_card_power(false);
            self.cold.sdram.watchdog();
        }
        self.stats = LinkStats::default();
        #[cfg(feature = "guest-ohs")]
        { self.icom_af = true; }
        // Re-drive external inputs into the fresh MAIN peripheral models.
        self.sub_pins = (!self.parts.sub.ready(), !self.parts.sub.reply_line());
        self.sub_lines();
        for &(port, mask) in &IDLE_HIGH { self.soc.dev.gpio.set_idle_high(port, mask); }
        self.soc.dev.gpio.set_pin(1, 0, true);
        self.soc.dev.gpio.set_pin(1, 1, true);
        self.soc.dev.extirq.set_pin(RTC_IRQ, !self.rtc_int);
        self.applied = Lines::default();
    }

    fn main_soc() -> Soc {
        let mut soc = Soc::new(crate::SOC);
        soc.dev.ssif.set_rx_fifo_phase(3, 0x9700, None);
        soc.dev.spibsc1 = rza1::spibsc::Spibsc::with_part(IC331_PART);
        // IC181's fielded QUAD default does not describe this serial-only
        // part. Factory CR1 = 0 until the guest changes it.
        soc.dev.spibsc1.set_cr1(rza1::spibsc::CR1_FACTORY);
        for &(port, mask) in &IDLE_HIGH {
            soc.dev.gpio.set_idle_high(port, mask);
        }
        for &(port, mask) in &WORD_SELECT {
            soc.dev.gpio.set_clock_pins(port, mask, crate::SOC.ssif_frame_hz);
        }
        // The sub CPU's reply is clocked in a byte or two per RE against a
        // 50 us MTU2 timeout; it must not wait for a timer event (rza1's
        // set_instant_sync_rx says why).
        // A restart from inside RXI3 still takes its byte time (rza1's
        // set_instant_sync_rx: the 9 Dec 0x20106dac lock-up).
        soc.dev.scif[SUBCPU_SCIF].set_instant_sync_rx(true);
        // Clearing TE loses the byte under way, as on the part (rza1
        // scif.rs, "Strict transmitter"), on every channel; stock E1.50
        // runs with it. Not `strict_tend`: see there why stock's DMA-fed
        // SUB frames need the forgiving TEND under hv.
        for s in soc.dev.scif.iter_mut() {
            s.strict_te = true;
        }
        #[cfg(feature = "subcpu-real")]
        soc.dev.scif[SUBCPU_SCIF].set_wire_slave(true);
        // [REMOTE] is a single-wire CI-V bus. The sender checks its own
        // bytes for collisions even when no external controller is attached.
        // USB (A), on CIV_SCIF, remains a separate full-duplex UART.
        soc.dev.scif[REMOTE_SCIF].set_echo(true);
        // E1.50 AN1 -> Vd curve -> CI-V 153, approximately 13.8 V by
        // a fit to real silicon. AN2=0 is idle RX drain current.
        // Provenance and the complete chain: notes/ic9700-vdid-meters.md.
        soc.dev.adc.set_channel(1, 743);
        soc.dev.adc.set_channel(2, 0);
        soc.dev.scif[6].set_external_clock_hz(crate::dd::BIT_RATE);
        // DREQ0 (P1_8) is the FPGA's FC_DREQ, which nothing here drives
        // (notes/ic9700-fpga-regs.md, CS1 +0x000): DMAC ch0 waits on it.
        soc.dmac.dreq0_idle = true;
        soc
    }

    /// Bind the private full-chip image once, before the guest starts.
    /// Ownership stays with SPIBSC1 across guest watchdog resets; no shared
    /// AUX slice aliases the bytes while the updater can program them.
    pub fn attach_ic331(&mut self, image: &'static mut [u8], clean: fn(usize, usize)) {
        assert_eq!(image.len(), IC331_SIZE, "IC331 requires the full 16 MiB part");
        // IC331 is one physical part on two buses: MAIN's SPIBSC1 and the
        // C5517's boot SPI. c55xprod read it from AUXF 0 before IC331 was
        // modelled; that slot is now this writable image, so the DSP gets a
        // read view of the same bytes, as on the radio, where a sector the
        // updater rewrites is what the DSP next boots from. The view aliases
        // SPIBSC1's mutable image; only E1.50's updater writes IC331, so an
        // ordinary dsp-c5517 run never has the two disagree.
        #[cfg(feature = "dsp-c5517")]
        self.parts.dsp.firmware(unsafe { core::slice::from_raw_parts(image.as_ptr(), image.len()) });
        self.soc.dev.spibsc1.attach(image, IC331_PART, clean);
        self.soc.dev.spibsc1.set_cr1(rza1::spibsc::CR1_FACTORY);
    }

    /// Socket sessions reset only their own queued/partial host frames.
    pub fn serial_session(&mut self, port: crate::serial::Port) {
        self.serial[port.index()].session();
    }
    pub fn serial_room(&self, port: crate::serial::Port) -> usize {
        self.serial[port.index()].room()
    }
    pub fn serial_feed(&mut self, port: crate::serial::Port, bytes: &[u8]) -> usize {
        #[cfg(feature = "guest-ohs")]
        { let _ = (port, bytes); 0 }
        #[cfg(not(feature = "guest-ohs"))]
        self.serial[port.index()].feed(bytes)
    }
    pub fn serial_take(&mut self, port: crate::serial::Port) -> Option<u8> {
        self.serial[port.index()].take()
    }

    /// Narrow standalone emulation ingress. Never changes the shared CI-V policy.
    #[cfg(feature = "tx-trace")]
    pub fn trace_civ(&mut self, body: &[u8]) -> bool {
        if !trace_body_allowed(body) || self.civ_room() < body.len() + 5 { return false; }
        for &b in [0xfe, 0xfe, 0xa2, 0xe0].iter().chain(body).chain([0xfd].iter()) {
            assert!(self.civ_in.push(b));
        }
        true
    }

    pub fn civ_room(&self) -> usize {
        CIV_BYTES - self.civ_in.len()
    }

    /// CI-V bytes from the network's client, onto SCIF0 (USB (A)).
    pub fn civ_feed(&mut self, data: &[u8]) -> usize {
        #[cfg(feature = "guest-ohs")]
        { let _ = data; 0 }
        #[cfg(not(feature = "guest-ohs"))]
        self.civ_guard.feed(data, 0xa2, CIV_BYTES - self.civ_in.len(), |frame| {
            for &b in frame { assert!(self.civ_in.push(b)); }
        })
    }

    pub fn civ_take(&mut self) -> Option<u8> {
        #[cfg(feature = "guest-ohs")]
        { None }
        #[cfg(not(feature = "guest-ohs"))]
        self.civ_out.pop()
    }

    #[cfg(feature = "guest-ohs")]
    pub fn console_room(&self) -> usize { CIV_BYTES - self.civ_in.len() }
    #[cfg(feature = "guest-ohs")]
    pub fn console_feed(&mut self, data: &[u8]) -> usize {
        let n = data.len().min(self.console_room());
        for (i, &b) in data[..n].iter().enumerate() {
            // Reserve enough reply space before consuming a command byte.
            // Never silently cut an evidence response under backpressure.
            if CIV_BYTES - self.civ_out.len() < 480 { return i; }
            let mut reply = parts::fpctl::Reply::new();
            let (guest, done) = self.console_control.feed(b, &mut self.parts.audio.capture, &mut reply);
            if guest { self.civ_in.push(b); }
            if done {
                for &v in b"hv " { self.civ_out.push(v); }
                for &v in reply.as_str().as_bytes() { self.civ_out.push(v); }
                self.civ_out.push(b'\n');
            }
        }
        n
    }
    #[cfg(feature = "guest-ohs")]
    pub fn console_take(&mut self) -> Option<u8> { self.civ_out.pop() }
    #[cfg(feature = "guest-ohs")]
    pub fn console_session(&mut self) { self.civ_in.clear(); self.civ_out.clear(); self.console_control = crate::tx_capture::ConsoleControl::new(); }

    pub fn read(&mut self, ctx: &Ctx, addr: u32, size: u8, mem: &mut dyn GuestMem) -> Option<(u32, &'static str)> {
        if let o @ 0..cpld::SIZE = addr.wrapping_sub(CS2_BASE) {
            #[cfg(feature = "cold-power")]
            self.cold_sync(ctx.now_ns);
            let mut v = self.parts.cpld.read(o, self.parts.dsp.request());
            #[cfg(feature = "cold-power")]
            if o & 0xe == 8 {
                use crate::cold::{CONF_DONE, FINAL_READY, NSTATUS};
                let c = &mut self.cold;
                v = (v & !(NSTATUS | CONF_DONE | FINAL_READY)) | c.fpga.status(ctx.now_ns, &c.rails);
                if self.stats.fpga_config_ns.is_none() && c.fpga.configs > 0 {
                    self.stats.fpga_config_ns = Some(ctx.now_ns);
                }
            }
            if o & 0xe == 4 {
                for rx in 0..2 {
                    let p = &self.parts.fpga.parameters;
                    let mode = ((p.word(0x400 + rx as u32 * 0x100) & (1 << 22) != 0)
                        && p.commits != 0)
                        .then(|| ((p.word(0x444 + rx as u32 * 0x100) >> 8) & 255) as u8);
                    v |= (self.parts.audio.rtd(rx, mode, ctx.now_ns) as u8) << (2 + rx);
                }
            }
            return Some((v as u32, if self.parts.cpld.accesses.first_stub { "cpld-stub-first" } else { "cpld" }));
        }
        if let o @ 0..fpga::SIZE = addr.wrapping_sub(CS1_BASE) {
            self.sync_receive_routing();
            self.parts.fpga.step(ctx.now_ns);
            let v = self.parts.fpga.read(o, size);
            if self.stats.fpga_ident_ns.is_none() && self.parts.fpga.ident_reads > 0 {
                self.stats.fpga_ident_ns = Some(ctx.now_ns);
            }
            return Some((v, if self.parts.fpga.accesses.first_stub { "fpga-stub-first" } else { "fpga" }));
        }
        #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
        if addr == map::GPIO_BASE + 0x200 {
            self.sub_link_probe.before_ack(self.parts.sub.link_sample(ctx.now_ns, self.stats.sub_from_cpu));
        }
        if addr == PPR5 || addr == map::GPIO_BASE + 0x200 {
            // Advance the SUB on both offer (P5_4) and ACK (P0_5) polls.
            // An interrupted offer yields for one foreground pass. If
            // EL2 timer service is late, returning a stale ACK-high can
            // otherwise exhaust MAIN's 200 us wait despite work being due.
            #[cfg(feature = "subcpu-real")]
            self.sub_sync(ctx, mem);
            #[cfg(not(feature = "subcpu-real"))]
            { self.parts.sub.step(ctx.now_ns); self.sub_lines(); }
        }
        let (mut bus, mut peers) = self.parts.bus(mem);
        let r = self.soc.read(ctx, addr, size, &mut bus, &mut peers);
        #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
        if addr == map::GPIO_BASE + 0x200 || addr == PPR5 {
            let mut sample = self.parts.sub.link_sample(ctx.now_ns, self.stats.sub_from_cpu);
            let value = r.map_or(0, |r| r.0);
            let (mask, high) = if addr == PPR5 { (8, value & 0x10 != 0) } else { (4, value & 0x20 != 0) };
            sample.pins = (sample.pins & !mask) | if high { mask } else { 0 };
            self.sub_link_probe.observe(if addr == PPR5 { b'O' } else { b'A' }, sample);
        }
        if addr.wrapping_sub(map::SCIF0_BASE) < SCIF_SPAN {
            self.service(ctx, mem);
        }
        r
    }

    /// `rza1::Soc::quiet_read`: no address it answers is one `read` steps
    /// a part, probes or services for.
    #[inline]
    pub fn quiet_read(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        self.soc.quiet_read(now_ns, addr, size)
    }

    /// The GIC's registers, which `read` and `write` hand to the SoC
    /// untouched (none is on CS1 or CS2, a SUB link pin, a UART or
    /// `fast_access`'s port 1), and the SoC answers before anything else
    /// (`rza1::Soc::gic_read`): so they can move the IRQ line and nothing
    /// else, `armhost::Machine::read_irq_only`'s promise, and never latch
    /// an unmodelled-access fault. None for any other address.
    #[inline]
    pub fn gic_read(&mut self, addr: u32, size: u8) -> Option<u32> {
        rza1::Soc::gic_read(&mut self.soc.gic, addr, size).map(|r| r.0)
    }

    /// `gic_read`'s write: true if `addr` was the GIC's.
    #[inline]
    pub fn gic_write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        rza1::Soc::gic_write(&mut self.soc.gic, addr, size, value).is_some()
    }

    pub fn write(&mut self, ctx: &Ctx, addr: u32, size: u8, value: u32, mem: &mut dyn GuestMem) -> Option<&'static str> {
        if let o @ 0..cpld::SIZE = addr.wrapping_sub(CS2_BASE) {
            let nconfig_before = self.parts.cpld.nconfig();
            let stream_before = self.parts.cpld.configuration_stream();
            self.parts.cpld.write(o, value as u8);
            if stream_before && !self.parts.cpld.configuration_stream() {
                // The CPLD clocks IC331's command-only READ during FPGA
                // configuration. Its completion returns the flash bus;
                // do not leave the prefix open to consume updater WREN.
                self.soc.dev.spibsc1.finish_external_read(ctx.now_ns);
            }
            #[cfg(not(feature = "cold-power"))]
            self.parts.dsp.set_control(self.parts.cpld.ctrl());
            #[cfg(feature = "cold-power")]
            {
                let (c, cp) = (&mut self.cold, &self.parts.cpld);
                c.fpga.set_nconfig(ctx.now_ns, cp.nconfig(), &c.rails);
                c.fpga.set_gate(ctx.now_ns, cp.written(0xc) & 0x40 != 0, &c.rails);
                self.cold_sync(ctx.now_ns);
            }
            if nconfig_before && !self.parts.cpld.nconfig() {
                self.parts.fpga.configuration_reset();
                self.parts.audio.usb.controls(crate::usb_codec::Controls::default());
                self.parts.audio.reset_rtd();
                for rx in [audio::MAIN, audio::SUB] {
                    self.parts.audio.set_gate(rx, false);
                    #[cfg(feature = "guest-ohs")]
                    self.parts.audio.set_af(rx, 0);
                }
            }
            #[cfg(not(feature = "cold-power"))]
            if self.stats.fpga_config_ns.is_none() && self.parts.cpld.configs > 0 {
                self.stats.fpga_config_ns = Some(ctx.now_ns);
            }
            return Some(if self.parts.cpld.accesses.first_stub { "cpld-stub-first" } else { "cpld" });
        }
        if let o @ 0..fpga::SIZE = addr.wrapping_sub(CS1_BASE) {
            #[cfg(feature = "guest-ohs")]
            if (0x7a0..0x7b8).contains(&o) && (size != 4 || o & 3 != 0) {
                return Some("guest-rx-unaligned");
            }
            #[cfg(feature = "guest-ohs")]
            let icom = {
                // The emulation ABI (+0x7a0..+0x7b8) is never Icom's.
                if (0x7a0..0x7b8).contains(&o) { self.icom_af = false; }
                self.icom_running()
            };
            let f = &mut self.parts.fpga;
            let before = f.audio_gate;
            f.write_sized(o, size, value);
            // A guest's own AF levels (+0x7b4) take over at its commit;
            // E1.50 commits the mailbox too, and keeps its own levels.
            #[cfg(feature = "guest-ohs")]
            if o == 0x73c && !icom {
                for rx in [audio::MAIN, audio::SUB] {
                    self.parts.audio.set_af(rx, f.guest_rx.af(rx));
                }
                self.icom_af = false;
            }
            if f.audio_gate != before {
                self.stats.audio_gate_writes += 1;
                for rx in [audio::MAIN, audio::SUB] {
                    self.parts.audio.set_gate(rx, f.gate_open(rx));
                }
            }
            let tag = if f.accesses.first_stub { "fpga-stub-first" } else { "fpga" };
            if o & !3 == 0x73c { self.sync_receive_routing(); }
            return Some(tag);
        }
        // Bytes SCIF3 has finished go to the SUB under the pin mux they
        // went out under, not the one this write is about to set: stock
        // hands P5_3 back to the port right after its last byte.
        if port5_register(addr.wrapping_sub(map::GPIO_BASE)) {
            self.sub_drain(ctx.now_ns);
        }
        #[cfg(feature = "cold-power")]
        let refreshing = self.soc.dev.bsc.refresh_running();
        let (mut bus, mut peers) = self.parts.bus(mem);
        let r = self.soc.write(ctx, addr, size, value, &mut bus, &mut peers);
        #[cfg(feature = "cold-power")]
        {
            self.cold.sdram.access(ctx.now_ns);
            if !refreshing && self.soc.dev.bsc.refresh_running() && self.cold.sdram.refresh_started(ctx.now_ns) {
                sdram_lost(mem);
            }
        }
        if addr.wrapping_sub(map::GPIO_BASE) < map::GPIO_SIZE {
            self.pins(ctx, mem);
        } else if addr.wrapping_sub(map::SCIF0_BASE) < SCIF_SPAN {
            self.service(ctx, mem);
        }
        r
    }

    /// Whether this board has a `fast_access` at all: a constant, so a
    /// radio without one pays nothing for the hypervisor's check.
    pub const FAST_ACCESS: bool = true;

    /// Whether `fast_access` may take an access to `addr`: a test cheap
    /// enough for the hypervisor to make on every data abort before it
    /// reads the clock.
    #[inline(always)]
    pub fn fast_candidate(addr: u32) -> bool {
        addr & !0xfff == map::GPIO_BASE
    }

    /// The short path for what the boot's bit-banged EEPROM reads hammer:
    /// PSR1 (SCL), PMSR1 (SDA, open drain) and PPR1 (SDA read back), about
    /// 4.5 million accesses (notes/ic9700.md, "Board against QEMU"). The
    /// value read, or Some(0) for a write; None, with nothing changed,
    /// when the access needs more than this, and the caller then takes
    /// `read` or `write` as for any other.
    ///
    /// The result is what `read`/`write` give, and the caller may skip
    /// everything it does after an ordinary access (re-arming the timer for
    /// a moved deadline, the CPU's IRQ line), because nothing here can move
    /// either:
    /// - A GPIO access through `Soc` is the device's read or write and its
    ///   settle, which for GPIO is nothing: no deadline, no IRQ, no DMA
    ///   request (rza1's DMA_SOURCES are SCIF, RSPI and SSIF).
    /// - A write is taken only if every pin it moves is P1_0 or P1_1
    ///   (`Gpio::fast_write`), and those go to the bit-banged bus and the
    ///   EEPROMs, which have no deadline and no interrupt. Moving anything
    ///   else (port 5's sub CPU lines, port 10's serial bus) is `write`'s.
    /// - Reads of PPR0/PPR5 are `read`'s: they step the sub CPU first.
    ///
    /// Host tests replay QEMU's trace of the boot's port-1 traffic and
    /// random traffic through both paths and compare every access.
    pub fn fast_access(&mut self, now_ns: u64, addr: u32, write: bool, value: u32) -> Option<u32> {
        let offset = addr.wrapping_sub(map::GPIO_BASE);
        let gpio = &mut self.soc.dev.gpio;
        if !write {
            if addr == PPR5 || addr == map::GPIO_BASE + 0x200 {
                return None;
            }
            let v = gpio.fast_read(offset, now_ns)?;
            self.stats.gpio_short += 1;
            return Some(v);
        }
        let mut moved = gpio.fast_write(offset, value, 1, 0b11)?;
        // What `pins` does for each change it pops, lowest pin first.
        while moved != 0 {
            moved &= moved - 1;
            self.bitbang_pins(now_ns);
        }
        self.stats.gpio_short += 1;
        Some(0)
    }

    /// P1_0 (SCL) or P1_1 (SDA) has moved: the master's levels onto the
    /// bit-banged bus, and the wire's SDA back onto the pin.
    #[inline(always)]
    fn bitbang_pins(&mut self, now: u64) {
        let (gpio, p, st) = (&mut self.soc.dev.gpio, &mut self.parts, &mut self.stats);
        let lv = gpio.out_level(1);
        let sda = p.i2c_pins.drive(now, lv & 1 != 0, lv & 2 != 0, &mut p.eeprom);
        gpio.set_pin(1, 1, sda);
        if st.i2c_bitbang_bytes != p.i2c_pins.bytes {
            st.i2c_bitbang_bytes = p.i2c_pins.bytes;
            st.i2c_bitbang_ns = Some((st.i2c_bitbang_ns.map_or(now, |s| s.0), now));
        }
    }

    /// A timer event: the SoC's deadlines, then the parts'.
    pub fn run_due(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.sync_receive_routing();
        { let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.run_due(ctx, &mut bus, &mut peers); }
        self.service(ctx, mem);
        // guest-ohs: only while Icom has the radio (it has configured the
        // FPGA, and nobody has handed over or committed other levels);
        // a guest started directly reads no Icom RAM at all.
        #[cfg(feature = "guest-ohs")]
        let icom = self.icom_running();
        #[cfg(not(feature = "guest-ohs"))]
        let icom = true;
        if icom && ctx.now_ns >= self.af_poll_ns {
            self.af_poll_ns = ctx.now_ns + AF_POLL_NS;
            self.parts.audio.usb.controls(crate::usb_codec::Controls::read(mem));
            let mut af = [0u8; 2];
            if mem.read(crate::AF_LEVELS, &mut af).is_ok() {
                self.parts.audio.set_af(audio::MAIN, af[0]);
                self.parts.audio.set_af(audio::SUB, af[1]);
            }
        }
        self.parts.audio.usb_tick(ctx.now_ns);
    }

    /// guest-ohs: is the guest Icom's E1.50? It has read the FPGA's "Icom"
    /// identity and configured the FPGA, has not written the emulation ABI
    /// (+0x7a0..+0x7b8), and no hand-over has happened.
    #[cfg(feature = "guest-ohs")]
    fn icom_running(&self) -> bool {
        self.icom_af && self.parts.cpld.configs > 0 && self.parts.fpga.ident_reads > 0
    }

    /// The hand-over hook has taken the CPU from Icom (hv's ohs_check):
    /// Icom's RAM is no longer Icom's, so the AF levels stay as last read.
    /// The FPGA and the receive chain carry on with Icom's last settings;
    /// squelch was Icom's software, so nothing closes the speaker now but
    /// the guest closing the FPGA's gate (+0x738): on a real IC-9700 the
    /// speaker carried open-squelch noise and the station under
    /// the hand-over software with SQL set before the hand-over, and went quiet the
    /// moment MAIN's gate was closed (2 Dec 2026).
    pub fn icom_handed_over(&mut self) {
        self.parts.cpld.serial.hand_over();
        #[cfg(feature = "guest-ohs")]
        if self.icom_af {
            self.parts.audio.freeze_speaker_levels();
            self.icom_af = false;
            self.parts.fpga.audio_gate |= fpga::GATE_MAIN | fpga::GATE_SUB;
            for rx in [audio::MAIN, audio::SUB] {
                self.parts.audio.set_gate(rx, true);
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let p = &self.parts;
        // A paced peer cannot publish another byte until Main consumes
        // the current one. Do not repeatedly arm an already-due FP event.
        let fp = if cfg!(feature = "civ-paced") && self.soc.dev.scif[FRONT_SCIF].rx_backlog() != 0 {
            None
        } else { p.fp.next_event_ns() };
        rza1::earliest([self.soc.next_event_ns(), fp, p.sub.next_event_ns(), p.rtc.next_event_ns(), #[cfg(feature="usb-gps")] self.gps.next_event_ns(self.soc.dev.scif[crate::gps::DATA_SCIF].rx_backlog()<32),
         #[cfg(feature = "cold-power")] self.cold.next_event_ns()])
    }

    /// A device changed outside MMIO: keep the FPGA SRAM in DMA's bus view.
    pub fn touch(&mut self, ctx: &Ctx, addr: u32, mem: &mut dyn GuestMem) {
        let (mut bus, mut peers) = self.parts.bus(mem);
        self.soc.touch(addr, ctx, &mut bus, &mut peers);
    }

    pub fn irq_line(&self) -> bool {
        self.soc.irq_line()
    }

    pub fn take_reset_request(&mut self) -> bool {
        self.soc.dev.wdt.take_reset_request()
    }

    pub fn panel(&mut self) -> Panel<'_> {
        Panel { fp: &mut self.parts.fp, lines: &mut self.parts.lines, capture: &mut self.parts.audio.capture, adc: &mut self.soc.dev.adc }
    }

    /// POWER onto PWRK: P1_5 and IRQ5, low while held.
    pub fn apply_lines(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        let l = self.parts.lines;
        if l == self.applied {
            return;
        }
        #[cfg(feature = "ohs-store-log")]
        if l.power { crate::control_trace::emit("power", &[]); }
        self.applied = l;
        #[cfg(feature = "subcpu-real")]
        self.parts.sub.inputs(ctx.now_ns, l.sub_inputs);
        // Byte 0x33 is active low: a closed contact reads 0.
        #[cfg(all(feature = "test-cwjack", not(feature = "subcpu-real")))]
        self.parts.sub.set_inputs(!l.key_jack & 3);
        self.soc.dev.gpio.set_pin(PWRK.0, PWRK.1, !l.power);
        self.soc.dev.extirq.set_pin(PWRK.2, !l.power);
        { let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.update_all(ctx, &mut bus, &mut peers); }
    }

    /// The sub CPU's two lines onto their pins.
    /// cold-power: the rails' collapse, the FPGA losing its configuration
    /// with them, and the DV DSP held in reset until its own boot from
    /// IC331 has finished (src/cold.rs). Called from every path that can
    /// see a change: pins, CPLD accesses and the timer service.
    #[cfg(feature = "cold-power")]
    fn cold_sync(&mut self, now: u64) {
        if self.cold.rails.sync(now) {
            // Unpowered, the FPGA is a blank part: the same reset as nCONFIG
            // low, the speaker's gates closed with it.
            self.parts.fpga.configuration_reset();
            self.parts.audio.reset_rtd();
            for rx in [audio::MAIN, audio::SUB] { self.parts.audio.set_gate(rx, false); }
        }
        // The native C5517 (dsp-c5517) boots itself from IC331 for real.
        #[cfg(not(feature = "dsp-c5517"))]
        {
            let ctrl = self.parts.cpld.ctrl();
            let bus = self.parts.cpld.written(0xc) & 0x80 != 0;
            let c = &mut self.cold;
            let running = c.dsp.control(now, ctrl & cpld::DSP_NRESET != 0, bus, &c.rails);
            self.parts.dsp.set_control(if running { ctrl } else { ctrl & !cpld::DSP_NRESET });
        }
        #[cfg(feature = "dsp-c5517")]
        self.parts.dsp.set_control(self.parts.cpld.ctrl());
    }

    /// cold-power, for tests and hv verbs: the DC input lost (true) or back.
    /// Only the always-on supply-good detector sees it at once: P4_11 and
    /// IRQ3 fall (RC, board map). The rails themselves follow PWRS, which a
    /// firmware that saw the detector drops; a real DC loss also takes the
    /// CPU, which this does not model.
    #[cfg(feature = "cold-power")]
    pub fn dc_loss(&mut self, lost: bool) {
        self.cold.rails.dc_loss(lost);
        self.soc.dev.gpio.set_pin(PDV.0 as usize, PDV.1 as u32, !lost);
        self.soc.dev.extirq.set_pin(3, !lost);
    }

    fn sub_lines(&mut self) {
        let now = (self.parts.sub.ready(), self.parts.sub.reply_line());
        if now != self.sub_pins {
            self.sub_pins = now;
            self.soc.dev.gpio.set_pin(0, 5, now.0);
            self.soc.dev.gpio.set_pin(5, 4, now.1);
        }
    }

    /// Advance the serial wire before advancing the companion to this
    /// access's time. GPIO polls and pin changes can otherwise run past a
    /// byte still queued in SCIF and deliver it after its SPI timeout.
    #[cfg(feature = "subcpu-real")]
    fn sub_sync(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        let clocked = self.sub_drain(ctx.now_ns);
        let sub = &mut self.parts.sub;
        sub.step(ctx.now_ns);
        self.stats.sub_log = sub.log;
        self.sub_lines();
        if clocked {
            let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.touch(scif(SUBCPU_SCIF), ctx, &mut bus, &mut peers);
        }
    }

    /// Bytes between the UARTs and the parts behind them, pins to the
    /// parts that watch them. After the accesses that can need it and at
    /// every timer event.
    fn service(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        #[cfg(feature = "guest-ohs")]
        let firmware_settings = self.icom_af;
        #[cfg(not(feature = "guest-ohs"))]
        let firmware_settings = true;
        #[cfg(feature = "dsp-c5517")]
        self.parts.dsp.advance();
        #[cfg(feature = "subcpu-real")]
        self.sub_sync(ctx, mem);
        let now = ctx.now_ns; #[cfg(feature="usb-gps")] self.gps_service(ctx,mem);
        #[cfg(feature = "cold-power")]
        self.cold_sync(now);
        #[cfg(not(feature = "subcpu-real"))]
        self.sub_drain(now);
        let (dev, p, st) = (&mut self.soc.dev, &mut self.parts, &mut self.stats);

        // The front unit on SCIF4.
        let s = &mut dev.scif[FRONT_SCIF];
        while let Some(b) = s.tx_take(now) {
            p.fp.cpu_write(now, b);
            #[cfg(feature = "front-trace")]
            crate::control_trace::front::byte(now, b);
            st.fp_from_cpu += 1;
        }
        p.fp.step(now);
        // Like SCIF0, E1.50's SCIF4 ISR (0x2007b684) drains the FIFO
        // and retains only its last byte. QEMU's opt-in paced profile must
        // not let EL2/renderer latency collapse several front bytes into
        // one interrupt. Keep the ordinary physical-wire profile unchanged.
        let fp_limit = if cfg!(feature = "civ-paced") { 1 } else { LINE_DEPTH };
        // TEST ONLY (test-sub-stall): the front unit's bytes to MAIN, timed,
        // so a keyed hold shows how long that link really stays silent.
        #[cfg(feature = "test-sub-stall")]
        let fp_pushed = push_limit(s, now, &mut || {
            let b = p.fp.take_byte(now);
            if let Some(b) = b { crate::sub_stall::emit(now, b'P', &[b]); }
            b
        }, &mut st.fp_to_cpu, fp_limit);
        #[cfg(not(feature = "test-sub-stall"))]
        let fp_pushed = push_limit(s, now, &mut || p.fp.take_byte(now), &mut st.fp_to_cpu, fp_limit);
        if st.fp_booted_ns.is_none() && p.fp.booted() {
            st.fp_booted_ns = Some(now);
        }

        // The sub CPU on SCIF3: its bytes (`sub_drain`, above), then its lines.
        #[cfg(not(feature = "subcpu-real"))]
        {
        p.sub.step(now);
        st.sub_log = p.sub.log;
        #[cfg(feature = "ohs-store-log")]
        self.sub_link_probe.observe(b'T', p.sub.link_sample(now, st.sub_from_cpu));
        }

        // CI-V, USB (A): no echo; the network's client is the far end.
        let s = &mut dev.scif[CIV_SCIF];
        while let Some(b) = s.tx_take(now) {
            st.civ_from_cpu += 1;
            if !self.civ_out.push(b) {
                st.civ_lost += 1;
            }
        }
        let civ = &mut self.civ_in;
        // QEMU's instruction clock also counts EL2 emulation. A slow ISR
        // can see several wire bytes together and stock E1.50's CI-V ISR
        // keeps only the last. The host controller may legally leave
        // gaps between characters: wait for consumption before its next
        // byte, on Pi and QEMU alike. Keep SCIF baud/FIFO/IRQ semantics.
        let limit = 1;
        let civ_pushed = push_limit(s, now, &mut || civ.pop(), &mut st.civ_to_cpu, limit);
        // Each arrival also pulses the port's activity line, IRQ0 (UDBSY,
        // P4_8, beside it): the firmware wakes from standby on it and times
        // its edges for the line's speed (bring-up.md, gate 26; QEMU pulses
        // it per byte). One pulse a batch: a falling edge latches IRQRR
        // bit 0 however many bytes came.
        if civ_pushed {
            dev.extirq.set_pin(CIV_IRQ, false);
            dev.extirq.set_pin(CIV_IRQ, true);
        }
        // Separate wire queues preserve connector identity and TX echo.
        // SCIF5 input belongs to CI-V only in DATA Function=CI-V; the
        // existing GPS producer owns GPS/Weather. Never replay queued
        // commands after a function change.
        let mut function = [0];
        let data_civ = firmware_settings && mem.read(crate::serial::DATA_FUNCTION, &mut function).is_ok()
            && function[0] == crate::serial::DATA_CIV;
        let mut serial_pushed = [false; 2];
        for port in crate::serial::Port::ALL {
            let index = port.index();
            let wire = &mut self.serial[index];
            let s = &mut dev.scif[port.scif()];
            // Backpressure the completed-byte queue instead of dropping
            // output while a connected host is slow.
            while !wire.output.is_full() {
                let Some(byte) = s.tx_take(now) else { break };
                assert!(wire.output.push(byte));
                wire.from_cpu += 1;
            }
            if index == 1 && !data_civ { wire.clear_input(); continue; }
            serial_pushed[index] = push_limit(s, now, &mut || wire.input.pop(), &mut wire.to_cpu, 1);
            if index == 0 && serial_pushed[index] {
                dev.extirq.set_pin(2, false);
                dev.extirq.set_pin(2, true);
            }
        }

        st.mdio_frames = (p.phy.smi.reads, p.phy.smi.writes);

        // The RTC's 1 Hz pulse onto IRQ4.
        p.rtc.step(now);
        let low = p.rtc.int_low(now);
        let rtc_changed = low != self.rtc_int;
        if rtc_changed {
            self.rtc_int = low;
            dev.extirq.set_pin(RTC_IRQ, !low);
        }

        if fp_pushed {
            let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.touch(scif(FRONT_SCIF), ctx, &mut bus, &mut peers);
        }
        if civ_pushed {
            let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.touch(scif(CIV_SCIF), ctx, &mut bus, &mut peers);
        }
        for port in crate::serial::Port::ALL {
            if serial_pushed[port.index()] {
                let (mut bus, mut peers) = self.parts.bus(mem);
                self.soc.touch(scif(port.scif()), ctx, &mut bus, &mut peers);
            }
        }
        if rtc_changed || civ_pushed || serial_pushed[0] {
            let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.touch(map::INTC_EXT_BASE, ctx, &mut bus, &mut peers);
        }
        self.pins(ctx, mem);
    }

    /// SCIF3's finished bytes and clocks to the SUB, as far as the pin mux
    /// lets them through (`SubMux`): with SCK3 not on P5_2 the SUB sees no
    /// clock at all; with TxD3 not on P5_3 it gets no data; with RxD3 not
    /// on P5_4 MAIN shifts in the idle line. True if a wire clock moved
    /// (the real SUB's MISO reached SCIF3).
    fn sub_drain(&mut self, now: u64) -> bool {
        let (dev, p, st) = (&mut self.soc.dev, &mut self.parts, &mut self.stats);
        let mux = SubMux::of(&dev.gpio);
        let s = &mut dev.scif[SUBCPU_SCIF];
        #[cfg(feature = "subcpu-real")]
        {
            let mut clocked = false;
            while let Some((time, mosi, receiving)) = s.take_wire_clock(now) {
                clocked = true;
                if !mux.sck {
                    st.sub_unmuxed += 1;
                    s.complete_wire_clock(0xff);
                    continue;
                }
                // No TxD3 on the pin: the SUB's MOSI is P5_3's own level,
                // which it already has from `send_now`.
                let mosi = if mux.txd { mosi } else { st.sub_unmuxed += mosi.is_some() as u64; None };
                let miso = p.sub.clock(time, mosi);
                if receiving && !mux.rxd { st.sub_unmuxed += 1; }
                s.complete_wire_clock(if mux.rxd { miso } else { 0xff });
                if mosi.is_some() { st.sub_from_cpu += 1; }
                if receiving { st.sub_to_cpu += 1; st.sub_reply_ns.get_or_insert(time); }
            }
            clocked
        }
        #[cfg(not(feature = "subcpu-real"))]
        {
            while let Some(b) = s.tx_take(now) {
                if mux.tx() {
                    p.sub.cpu_byte(b);
                    st.sub_from_cpu += 1;
                } else {
                    st.sub_unmuxed += 1;
                }
            }
            let clocks = s.take_sync_rx_clocks();
            if mux.sck { p.sub.receive_clocks(clocks); } else { st.sub_unmuxed += clocks as u64; }
            false
        }
    }

    /// P5_3's level (`sub_p53`) to the SUB when it has moved: the send-now
    /// line between requests. While SCIF3 owns the pin and MAIN holds the
    /// request (P5_5 low) it is serial data, delivered as bytes by
    /// `sub_drain`, so its character-by-character levels are not send-now
    /// edges; the level is taken up again once the pin or the request
    /// changes. True if a reply went into SCIF3.
    fn sub_p53_sync(&mut self, now: u64) -> bool {
        let g = &self.soc.dev.gpio;
        let s = &self.soc.dev.scif[SUBCPU_SCIF];
        let mux = SubMux::of(g);
        let requesting = g.out_level(5) & (1 << 5) == 0;
        if mux.txd && requesting {
            return false;
        }
        let high = sub_p53(g, s);
        if high == self.sub_p53 {
            return false;
        }
        self.sub_p53 = high;
        let (dev, p, st) = (&mut self.soc.dev, &mut self.parts, &mut self.stats);
        let mut out = [0u8; crate::subcpu::REPLY_MAX];
        let n = p.sub.send_now(now, high, &mut out);
        #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
        self.sub_link_probe.observe(if high { b's' } else { b'S' }, p.sub.link_sample(now, st.sub_from_cpu));
        if n == 0 {
            return false;
        }
        if !mux.rx() {
            // The SUB clocks its reply out to a pin MAIN is not listening on.
            st.sub_unmuxed += n as u64;
            return false;
        }
        let s = &mut dev.scif[SUBCPU_SCIF];
        for &b in &out[..n] {
            s.rx_push(now, b);
        }
        st.sub_to_cpu += n as u64;
        st.sub_reply_ns.get_or_insert(now);
        true
    }

    /// Pins to the parts that watch them, and the sub CPU's lines back:
    /// after every GPIO write, alone. That is most of the boot's traps (the
    /// EEPROMs are read by bit-banging port 1, some 4.5 million GPIO
    /// accesses), so it does nothing else; the first board run, which ran
    /// the whole `service` after each, took 850 ns a GPIO access.
    fn pins(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        #[cfg(feature = "subcpu-real")]
        self.sub_sync(ctx, mem);
        let now = ctx.now_ns;
        let mut sub_pushed = false;
        while let Some(c) = self.soc.dev.gpio.pop_change() {
            if let (1, 0) | (1, 1) = (c.port, c.bit) {
                self.bitbang_pins(now);
                continue;
            }
            // P5_10/SCRES joins P5_3/P5_5 here, not P5_6/FRES: a reset
            // asserted on the sub's own net must drain its pending wire
            // clocks first, same as the handshake lines do.
            if c.port == 5 && matches!(c.bit, 3 | 5 | 10) {
                sub_pushed |= self.sub_drain(now);
            }
            let (p, st) = (&mut self.parts, &mut self.stats);
            match (c.port, c.bit) {
                (5, 10) => p.sub.reset_line(now, c.high),
                // FRES: the front unit's own reset, not the sub's
                // (notes/ic9700-subreset.md's correction). Low holds it
                // with its volatile state discarded and its UART idle.
                (5, 6) => p.fp.set_reset(now, !c.high),
                (5, 5) => {
                    p.sub.request(now, c.high)
                }
                // P5_3 is the pin's level, not its latch: `sub_p53_sync`.
                (10, _) => {
                    st.port10_words += 1;
                    p.cpld.serial.pin(c.bit, c.high);
                },
                PHY_RESET => p.phy.regs.set_reset(now, !c.high),
                _ => {}
            }
            #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
            if c.port == 5 && matches!(c.bit, 5 | 10) {
                let event = match (c.bit, c.high) {
                    (5, false) => b'R', (5, true) => b'r', _ => b'N',
                };
                self.sub_link_probe.observe(event, p.sub.link_sample(now, st.sub_from_cpu));
            }
            if c.port == 5 && matches!(c.bit, 3 | 5) {
                sub_pushed |= self.sub_p53_sync(now);
            }
        }
        // A write to PMC5/PFCAE5/PIPC5 (or SCIF3's SCR/SPTR, `service`
        // ends here) moves no latch but can move the pin.
        sub_pushed |= self.sub_p53_sync(now);
        // Not from the change queue: rza1 reports an input pin as high (its
        // pulled-up reading), but PWRS and SDPWS are on only while driven
        // high - undriven, after reset, the radio is off and the slot dark
        // (INF: both switch through transistors whose gates idle off).
        #[cfg(feature = "cold-power")]
        {
            let g = &self.soc.dev.gpio;
            let driven_high = |(port, bit): (u8, u8)| {
                matches!(g.pin_mode(port as usize, bit as u32), rza1::gpio::PinMode::Port { output: true })
                    && g.out_level(port as usize) & (1 << bit) != 0
            };
            let (pwrs, sdpws) = (driven_high(PWRS), driven_high(SDPWS));
            self.cold.rails.pwrs(now, pwrs);
            self.soc.dev.sdhi0.set_card_power(sdpws);
            self.cold_sync(now);
        }

        self.sub_lines();
        if sub_pushed {
            let (mut bus, mut peers) = self.parts.bus(mem);
            self.soc.touch(scif(SUBCPU_SCIF), ctx, &mut bus, &mut peers);
        }
    }

    // ---- the live receiver ------------------------------------------------
    //
    // hv's network carries rf_bridge.py's stream (tcp 7301); the bridge
    // follows the radio over CI-V (tcp 7300, address 0xA2). Legacy headers
    // address MAIN; receiver byte 1 addresses SUB independently.

    pub fn rf_connect(&mut self) {
        self.rf.connect();
    }

    pub fn rf_disconnect(&mut self) {
        self.parts.fpga.dd.reset();
        self.rf.disconnect(&mut RfInto(&mut self.parts.audio, &mut self.parts.fpga));
    }

    pub fn rf_feed(&mut self, ctx: &Ctx, data: &[u8], mem: &mut dyn GuestMem) {
        crate::receive::sync_scope_axes(&mut self.parts.fpga, mem);
        self.sync_receive_routing();
        self.rf.feed(ctx.now_ns, data, &mut DdRf {
            receive: RfInto(&mut self.parts.audio, &mut self.parts.fpga), scif: &mut self.soc.dev.scif[6], ctx,
        });
        self.touch(ctx, scif(6), mem);
    }

    /// An emulated cable partner. Clause 28 ANAR: selector 802.3,
    /// 100BASE-TX full duplex. This does not feed Ethernet ingress or RF TX.
    pub fn lan_partner(&mut self, connected: bool) {
        self.parts.phy.regs.set_partner(connected.then_some(1 | (1 << 8)));
    }

    /// Ethernet MAC egress, without preamble/FCS, for a host LAN backend.
    /// DD packets reach this queue through the firmware and E-DMAC.
    pub fn lan_take(&mut self, out: &mut [u8]) -> usize { self.soc.dev.ether.take_frame(out) }

    /// Every 100 ms: staleness and scope/audio activity for the source.
    pub fn rf_tick(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, listening: bool) {
        crate::receive::sync_scope_axes(&mut self.parts.fpga, mem);
        self.sync_receive_routing();
        for rx in 0..2 {
            let mut line = [0; 128];
            if let Some(n) = crate::receiver_words::tuning_line(&self.parts, rx, &mut line) {
                self.rf.send_line(&line[..n]);
            }
        }
        let rows = self.parts.fpga.scopes.iter().map(|s| s.rows).sum();
        self.rf.tick(ctx.now_ns, &mut DdRf {
            receive: RfInto(&mut self.parts.audio, &mut self.parts.fpga), scif: &mut self.soc.dev.scif[6], ctx,
        }, listening, rows);
    }

    pub fn rf_out_take(&mut self) -> Option<u8> {
        self.rf.out_take()
    }
}

/// DD's only connection to the guest is the existing receive SCIF.
struct DdRf<'a> {
    receive: RfInto<'a>,
    scif: &'a mut rza1::scif::Scif,
    ctx: &'a Ctx,
}
impl parts::rflink::RfSink for DdRf<'_> {
    fn iq(&mut self, rate: u32, centre: i64, dial: i64, samples: &[[i16; 2]]) {
        use hv_core::mmio::Device;
        if !crate::adc_routing::available(self.receive.1, 0) {
            self.receive.1.dd.reset();
            return;
        }
        // Clocked external receive only. Firmware opens this in DD; an
        // I/Q source cannot enable it or select a mode in the guest.
        let scr = self.scif.read(self.ctx, 8, 2);
        if !self.scif.sync() || scr & 0x33 != 0x12 {
            self.receive.1.dd.reset();
            return;
        }
        if !self.receive.1.dd.configure(rate, centre, dial) { return; }
        for &sample in samples {
            if let Some(b) = self.receive.1.dd.push(sample) {
                self.scif.rx_push(self.ctx.now_ns, b);
            }
        }
    }
    fn audio_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        self.receive.audio_for(rx, rate, pcm);
    }
    fn if_audio_for(&mut self, rx: u8, pcm: &[i16]) { self.receive.if_audio_for(rx, pcm); }
    fn if_audio(&mut self, pcm: &[i16]) { self.receive.if_audio(pcm); }
    fn level_for(&mut self, rx: u8, level: i32) { self.receive.level_for(rx, level); }
    fn spectrum_for(&mut self, rx: u8, now: u64, start: i64, step: i64, bins: &[i16]) {
        self.receive.spectrum_for(rx, now, start, step, bins);
    }
    fn off_for(&mut self, rx: u8) {
        if rx == 0 { self.receive.1.dd.reset(); }
        self.receive.off_for(rx);
    }
    fn audio(&mut self, rate: u32, pcm: &[i16]) { self.receive.audio(rate, pcm); }
    fn level(&mut self, level: i32) { self.receive.level(level); }
    fn vfo(&mut self, hz: i64) { self.receive.vfo(hz); }
    fn spectrum(&mut self, now: u64, start: i64, step: i64, bins: &[i16]) {
        self.receive.spectrum(now, start, step, bins);
    }
    fn off(&mut self) {
        self.receive.1.dd.reset();
        self.receive.off();
    }
}

const fn scif(n: usize) -> u32 {
    map::SCIF0_BASE + n as u32 * map::SCIF_STRIDE
}

/// What a part has for the CPU onto the UART's wire, which paces it; never
/// more than the wire holds.
fn push_limit(s: &mut rza1::scif::Scif, now: u64, take: &mut dyn FnMut() -> Option<u8>, count: &mut u64, limit: usize) -> bool {
    let mut any = false;
    while s.rx_backlog() < limit {
        let Some(b) = take() else { break };
        s.rx_push(now, b);
        *count += 1;
        any = true;
    }
    any
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use hv_core::mmio::testkit::Ram;
    use std::vec::Vec;

    /// The PC emulator's speed menu after boot: the tick is already
    /// counting at the physical clock when the user picks Fastest (32 ns).
    #[test]
    fn main_work_clock_changes_while_the_tick_runs() {
        use hv_core::mmio::{Device, Io, testkit::Irqs};
        let mut b = Board::new(&[], 0, &[]);
        b.set_main_work_clock(0, 2);
        let m = &mut b.soc.dev.mtu2;
        let mut irq = Irqs::default();
        let mut ram = Ram::new(0, 0);
        let at = |now_ns| Ctx { now_ns };
        m.write(&at(0), 0x218, 2, 8000); // TGRA3, free-running P0
        m.write(&at(0), 0x208, 1, 1); // enable TGIA3
        m.write(&at(0), 0x280, 1, 0x40); // start channel 3
        m.update(&at(0), &mut Io { irq: &mut irq, mem: &mut ram });
        assert_eq!(m.next_event_ns(), Some(250_000));
        // 2,000 counts in; the other 6,000 take four times their 187.5 us.
        b.set_main_work_clock(62_500, 32);
        let m = &mut b.soc.dev.mtu2;
        m.update(&at(62_500), &mut Io { irq: &mut irq, mem: &mut ram });
        assert_eq!(m.next_event_ns(), Some(62_500 + 750_000));
        assert_eq!(m.read(&at(62_500), 0x210, 2), 2000);
    }

    /// A new radio is the version its release is for: EUR for an E
    /// release, Japan (no diodes) for a J one, whether its erased parts
    /// read 0x00 or 0xFF. A radio whose firmware has written its settings
    /// keeps the matrix MAIN recorded, Japan included, whatever release
    /// it then runs; a record without its cleared fourth byte is not one.
    #[test]
    fn a_new_radio_is_its_releases_version_and_a_used_one_keeps_its_own() {
        std::thread::Builder::new().stack_size(64 << 20).spawn(|| {
            let set = |image: &mut [u8], l: u32, b: u8| {
                let (dev, word) = eeprom::locate(l);
                image[usize::from(dev - 0x50) * eeprom::HALF + usize::from(word)] = b;
            };
            let matrix = |image: &[u8], sub_region: &str| {
                let mut b = Board::new(image, 0, &[]);
                b.set_release_units(DVDSP_VERSION, FPGA_VERSION, sub_region);
                b.parts.sub.id_matrix()
            };
            for blank in [0x00u8, 0xff] {
                let image = std::vec![blank; 4 * eeprom::HALF];
                assert_eq!(Board::new(&image, 0, &[]).parts.sub.id_matrix(), EUR_ID_MATRIX);
                assert_eq!(matrix(&image, "2.10-E00"), EUR_ID_MATRIX);
                assert_eq!(matrix(&image, "2.10-J00"), [0; 3]);
            }
            let mut used = std::vec![0xffu8; 4 * eeprom::HALF];
            for (i, &c) in b"SX3913 V5.41-E00".iter().enumerate() {
                set(&mut used, SETTINGS_SIGNATURE + i as u32, c);
            }
            for (i, b) in [0u8, 0, 0, 0].into_iter().enumerate() {
                set(&mut used, ID_MATRIX_IN_EEPROM + i as u32, b);
            }
            assert_eq!(matrix(&used, "2.10-E00"), [0; 3]);
            for (i, b) in [0xe5u8, 0x5f, 0x01].into_iter().enumerate() {
                set(&mut used, ID_MATRIX_IN_EEPROM + i as u32, b);
            }
            assert_eq!(matrix(&used, "2.10-J00"), [0xe5, 0x5f, 0x01]);
            set(&mut used, ID_MATRIX_IN_EEPROM + 3, 0xff);
            assert_eq!(matrix(&used, "2.10-E00"), EUR_ID_MATRIX);
        }).unwrap().join().unwrap();
    }

    #[test]
    fn main_work_clock_preserves_fast_timing_and_survives_watchdog_reset() {
        use hv_core::mmio::{Device, Io, testkit::Irqs};
        for ns in [1u32, 3, 8, 12, 16, 24, 32] {
            let mut b = Board::new(&[], 0, &[]);
            b.set_main_work_clock(0, ns);
            for _ in 0..2 {
                let m = &mut b.soc.dev.mtu2;
                let mut irq = Irqs::default();
                let mut ram = Ram::new(0, 0);
                let at = |now_ns| Ctx { now_ns };
                m.write(&at(0), 0x218, 2, 8000); // TGRA3, free-running P0
                m.write(&at(0), 0x208, 1, 1); // enable TGIA3
                m.write(&at(0), 0x280, 1, 0x40); // start channel 3
                m.update(&at(0), &mut Io { irq: &mut irq, mem: &mut ram });
                let due = (250_000 * ns.max(8) as u64).div_ceil(8);
                assert_eq!(m.next_event_ns(), Some(due));
                m.update(&at(due - 1), &mut Io { irq: &mut irq, mem: &mut ram });
                assert!(!irq.high(rza1::map::MTU2_TGI3A_IRQ));
                m.update(&at(due), &mut Io { irq: &mut irq, mem: &mut ram });
                assert!(irq.high(rza1::map::MTU2_TGI3A_IRQ));
                assert_eq!(m.read(&at(due), 0x210, 2), 8000);
                b.main_watchdog_reset();
            }
        }
    }

    #[test]
    fn paced_civ_waits_for_consumption_even_when_the_cpu_is_late() {
        use hv_core::mmio::Device;
        use std::collections::VecDeque;
        let mut scif = rza1::scif::Scif::new(0, 64_000_000);
        let at = |ns| Ctx { now_ns: ns };
        // Async 8N1, receiver enabled, trigger one. No IRQ shortcuts.
        scif.write(&at(0), 0x04, 1, 51);
        scif.write(&at(0), 0x08, 2, 0x50);
        let frame = [0xfe,0xfe,0xa2,0xe0,5,0,0,0x10,0x96,0x12,0xfd];
        let mut source: VecDeque<u8> = frame.into_iter().collect();
        let mut count = 0;
        let mut got = Vec::new();
        let mut now = 0;
        for _ in 0..frame.len() {
            assert!(push_limit(&mut scif, now, &mut || source.pop_front(), &mut count, 1));
            assert_eq!(scif.rx_backlog(), 1);
            // A whole frame could arrive during this deliberate ISR delay.
            now += scif.byte_time_ns()*32;
            assert!(!push_limit(&mut scif, now, &mut || source.pop_front(), &mut count, 1));
            assert_eq!(scif.read(&at(now), 0x24, 2) & 1, 0, "no overrun");
            got.push(scif.read(&at(now), 0x14, 1) as u8);
        }
        assert_eq!(got, frame);
        assert_eq!(count, frame.len() as u64);
        assert!(source.is_empty());
    }

    #[test]
    #[cfg(feature = "civ-paced")]
    #[cfg(not(feature = "frontcpu-real"))]
    fn paced_front_preserves_identify_when_main_is_late() {
        use hv_core::mmio::Device;
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram::new(map::RAM_BASE, 0x1000);
        b.soc.dev.scif[FRONT_SCIF].write(&at(0), 0x04, 1, 51);
        b.soc.dev.scif[FRONT_SCIF].write(&at(0), 0x08, 2, 0x50);
        for byte in [0xfe, 0xf0, 0xfd] { b.parts.fp.cpu_write(0, byte); }
        let mut got = Vec::new();
        let mut expected = Vec::from([0xfe, 0xf1, 0xfd, 0xfe, 0]);
        expected.extend(b.parts.fp.report());
        expected.push(0xfd);
        for n in 1..=expected.len() {
            let t = n as u64 * 50_000_000;
            b.run_due(&at(t), &mut ram);
            assert_eq!(b.soc.dev.scif[FRONT_SCIF].rx_backlog(), 1);
            // An arbitrarily late ISR still sees one byte, including when
            // a second board service occurs before it consumes that byte.
            b.run_due(&at(t + 10_000_000), &mut ram);
            assert_eq!(b.soc.dev.scif[FRONT_SCIF].rx_backlog(), 1);
            got.push(b.read(&at(t + 10_000_000), SCIF4 + 0x14, 1, &mut ram).unwrap().0 as u8);
            assert_eq!(b.soc.dev.scif[FRONT_SCIF].read(&at(t + 10_000_000), 0x24, 2) & 1, 0);
        }
        assert_eq!(got, expected);
    }

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    struct Rig {
        b: Board,
        m: Ram,
        t: u64,
    }

    const PSR: u32 = map::GPIO_BASE + 0x100;
    const PPR: u32 = map::GPIO_BASE + 0x200;
    const PM: u32 = map::GPIO_BASE + 0x300;
    const SCIF3: u32 = map::SCIF0_BASE + 3 * map::SCIF_STRIDE;
    const SCIF4: u32 = map::SCIF0_BASE + 4 * map::SCIF_STRIDE;
    const PMC: u32 = map::GPIO_BASE + 0x400;
    const PFC: u32 = map::GPIO_BASE + 0x500;
    const PFCAE: u32 = map::GPIO_BASE + 0xa00;
    const PIPC: u32 = map::GPIO_BASE + 0x4200;

    impl Rig {
        fn new(eeprom: &[u8]) -> Rig {
            // Modules on, as the firmware leaves those it uses.
            let mut b = Board::new(eeprom, 1_763_800_000, &[]);
            b.soc.ungate_all();
            Rig { b, m: Ram::new(map::RAM_BASE, 0x1000), t: 0 }
        }
        fn w(&mut self, addr: u32, size: u8, v: u32) {
            self.b.write(&at(self.t), addr, size, v, &mut self.m).expect("modelled");
        }
        fn r(&mut self, addr: u32, size: u8) -> u32 {
            self.b.read(&at(self.t), addr, size, &mut self.m).expect("modelled").0
        }
        fn run(&mut self, until: u64) {
            while let Some(t) = self.b.next_event_ns().filter(|&t| t <= until) {
                self.t = self.t.max(t);
                self.b.run_due(&at(self.t), &mut self.m);
            }
            self.t = until;
            self.b.run_due(&at(self.t), &mut self.m);
        }
        /// Stock E1.50's port 5 at rest (~/.config/ohs/regcat): SCK3 on
        /// P5_2 and RxD3 on P5_4 as the 5th alternative with direct I/O,
        /// P5_3 a port.
        fn sub_mux_idle(&mut self) {
            self.w(PFC + 20, 2, 0x0300);
            self.w(PFCAE + 20, 2, 0x0117);
            self.w(PIPC + 20, 2, 0x0317);
            self.w(PMC + 20, 2, 0x0317);
        }
        /// P5_3 to TxD3 for a request and back, as stock does: bit 3 of
        /// PFCAE5, PIPC5 and PMC5 together, with TE clear.
        fn sub_mux_send(&mut self, on: bool) {
            let bit = if on { 8 } else { 0 };
            self.w(PFCAE + 20, 2, 0x0117 | bit);
            self.w(PIPC + 20, 2, 0x0317 | bit);
            self.w(PMC + 20, 2, 0x0317 | bit);
        }
        fn send(&mut self, base: u32, bytes: &[u8]) {
            for &b in bytes {
                self.w(base + 0x0c, 1, b as u32);
                let bt = self.b.soc.dev.scif[((base - map::SCIF0_BASE) / map::SCIF_STRIDE) as usize].byte_time_ns();
                self.run(self.t + bt);
            }
        }
    }

    /// The firmware's writes to the FPGA's +0x738 (QEMU, the squelches
    /// opened one by one) gate each receiver; its AF levels in RAM set the
    /// gains, read at the next timer event.
    #[test]
    #[cfg(not(feature = "guest-ohs"))]
    fn audio_gates_and_af_levels_reach_the_fpga_audio() {
        let mut b = Board::new(&[], 1_763_800_000, &[]);
        let mut m = Ram::new(0x2041_0000, 0x1000);
        let w = |b: &mut Board, m: &mut Ram, v: u32| b.write(&at(0), CS1_BASE + 0x738, 4, v, m).expect("modelled");
        w(&mut b, &mut m, 0x1);
        assert!(b.parts.audio.gate(audio::MAIN) && !b.parts.audio.gate(audio::SUB));
        w(&mut b, &mut m, 0x101);
        assert!(b.parts.audio.gate(audio::SUB));
        w(&mut b, &mut m, 0x0);
        assert!(!b.parts.audio.gate(audio::MAIN) && !b.parts.audio.gate(audio::SUB));
        assert_eq!(b.stats.audio_gate_writes, 3);
        m.bytes[0x61c] = 200;
        m.bytes[0x61d] = 7;
        b.run_due(&at(1_000_000), &mut m);
        assert_eq!((b.parts.audio.af(audio::MAIN), b.parts.audio.af(audio::SUB)), (200, 7));
    }

    /// rf_bridge.py's stream on the network's port becomes MAIN's audio,
    /// and the bridge hears the status line it keeps its receiver by.
    #[test]
    fn the_live_receiver_feeds_main() {
        let mut b = Board::new(&[], 1_763_800_000, &[]);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        b.rf_connect();
        let mut a = 12_000u32.to_le_bytes().to_vec();
        for i in 0..240i16 {
            a.extend((i * 50).to_le_bytes());
        }
        let mut f = std::vec![b'R', b'F', b'A', 0];
        f.extend((a.len() as u32).to_le_bytes());
        f.extend(&a);
        b.rf_feed(&at(0), &f, &mut m);
        assert!(b.parts.audio.rf_live() && b.rf.is_live());
        assert_eq!(b.rf.samples, 240);
        b.rf_tick(&at(1_000_000_000), &mut m, true);
        let line: Vec<u8> = core::iter::from_fn(|| b.rf_out_take()).collect();
        assert!(line.ends_with(b"status listening=1 scope=0\n"));
        b.rf_disconnect();
        assert!(!b.parts.audio.rf_live());
    }

    /// SSIF1, DX_REC, as the firmware's audio bring-up runs it
    /// (audio-path.md: DMA channel 5 on DMARS 0xe6, CHCFG 0x61122265,
    /// continuous ping-pong sets of 0x240 bytes) and its 250 us tick takes
    /// each filled set: MAIN's tone in L, SUB's in R, and the speaker
    /// hearing MAIN once its gate is open.
    #[test]
    fn dx_rec_by_dma_as_the_firmware_runs_it() {
        use hv_core::pcm::Ring;
        static SPK: Ring<32768> = Ring::new();
        const CH5: u32 = map::DMAC_BASE + 5 * 0x40;
        const RDR: u32 = map::SSIF0_BASE + map::SSIF_STRIDE + 0x1c;
        const BUF: u32 = map::RAM_BASE + 0x400;
        const SET: u32 = 0x240;
        let mut r = Rig::new(&[]);
        r.b.parts.audio.set_config(audio::Config { noise: 0, ..audio::Config::default() });
        r.b.parts.audio.set_speaker(&SPK);
        r.b.parts.audio.set_af(audio::MAIN, 255);
        r.w(CS1_BASE + 0x738, 4, 0x1);
        r.w(map::DMARS_BASE + 8, 4, 0xe6 << 16);
        r.w(CH5 + 0x2c, 4, 0x6112_2265);
        for (k, v) in [RDR, BUF, SET, RDR, BUF + SET, SET].into_iter().enumerate() {
            r.w(CH5 + 4 * k as u32, 4, v);
        }
        r.w(CH5 + 0x28, 4, 1);
        r.w(map::SSIF0_BASE + map::SSIF_STRIDE + 0x10, 4, 0x04); // SSIFCR.RIE: the DMA request
        r.w(map::SSIF0_BASE + map::SSIF_STRIDE, 4, 1); // SSICR.REN
        let (mut l, mut rr) = (Vec::new(), Vec::new());
        while r.t < 40_000_000 {
            let t = r.t + 250_000;
            r.run(t);
            let st = r.r(CH5 + 0x24, 4);
            if st & 0x20 == 0 {
                continue;
            }
            let at = if st & 0x80 != 0 { BUF } else { BUF + SET };
            let mut b = [0u8; SET as usize];
            r.m.read(at, &mut b).unwrap();
            // DX_REC: SUB in the even word, MAIN in the odd one (audio.rs).
            for f in b.chunks(8) {
                rr.push(i32::from_le_bytes(f[..4].try_into().unwrap()) >> 8);
                l.push(i32::from_le_bytes(f[4..].try_into().unwrap()) >> 8);
            }
            r.w(CH5 + 0x28, 4, 0x20);
            // E1.50's pump sets REN | DEM again each half (0x200e7160).
            let cfg = r.r(CH5 + 0x2c, 4);
            r.w(CH5 + 0x2c, 4, cfg | 0x4100_0000);
        }
        let zc = |x: &[i32]| x.windows(2).filter(|w| w[0] < 0 && w[1] >= 0).count();
        assert!(l.len() >= 3000, "{} frames", l.len());
        let secs = l.len() as f64 / 96_000.0;
        assert!((zc(&l) as f64 / secs - 1000.0).abs() < 40.0, "MAIN in L: {}", zc(&l) as f64 / secs);
        assert!((zc(&rr) as f64 / secs - 1500.0).abs() < 40.0, "SUB in R: {}", zc(&rr) as f64 / secs);
        let mut v = std::vec![0i16; SPK.len()];
        let n = SPK.pop(&mut v);
        assert!(n as f64 >= l.len() as f64 / 2.0 * 0.9, "{n} speaker samples");
        let sp: Vec<i32> = v[n / 2..n].iter().map(|&x| x as i32).collect();
        let f = zc(&sp) as f64 / (sp.len() as f64 / 48_000.0);
        assert!((f - 1000.0).abs() < 60.0, "the speaker hears MAIN only: {f}");
    }

    #[test]
    #[cfg(not(feature = "guest-ohs"))]
    fn coverage_frames_reach_usb_scif0_intact_without_remote_echo() {
        for body in [&[0x16, 0x5a, 1][..], &[0x16, 0x59], &[0x20, 2, 2],
                     &[0x27, 0x15, 0], &[8, 0, 2], &[9], &[6, 0x22]] {
            let mut r = Rig::new(&[]);
            let usb = scif(CIV_SCIF);
            r.w(usb, 2, 0);
            r.w(usb + 4, 1, 107);
            r.w(usb + 8, 2, 0x30);
            let wire = [&[0xfe, 0xfe, 0xa2, 0xe0][..], body, &[0xfd]].concat();
            for byte in &wire {
                assert_eq!(r.b.civ_feed(&[*byte]), 1);
            }
            // A CPU poll services the network queue, then the wire needs
            // elapsed byte time before SCIF's receive FIFO can be read.
            let _ = r.r(usb + 0x1c, 2);
            r.run(20_000_000);
            let mut got = Vec::new();
            for _ in 0..wire.len() {
                r.run(r.t + r.b.soc.dev.scif[CIV_SCIF].byte_time_ns());
                assert_ne!(r.r(usb + 0x1c, 2) & 0x1f, 0);
                got.push(r.r(usb + 0x14, 1) as u8);
            }
            assert_eq!(got, wire);
            assert_eq!(r.r(scif(REMOTE_SCIF) + 0x1c, 2) & 0x1f, 0);
            assert_eq!(r.b.civ_take(), None, "USB input does not echo to host");
        }
    }

    #[test]
    #[cfg(not(feature = "guest-ohs"))]
    fn host_civ_retains_every_byte_when_the_guest_is_late() {
        let mut r = Rig::new(&[]);
        let usb = scif(CIV_SCIF);
        r.w(usb + 4, 1, 16);
        r.w(usb + 8, 2, 0x50);
        let query = [0xfe, 0xfe, 0xa2, 0xe0, 0x1a, 5, 3, 4, 0xfd];
        assert_eq!(r.b.civ_feed(&query), query.len());
        for byte in query {
            r.run(r.t + 100_000_000);
            assert_eq!(r.b.soc.dev.scif[CIV_SCIF].rx_backlog(), 1);
            assert_eq!(r.r(usb + 0x24, 2) & 1, 0, "no overrun");
            assert_eq!(r.r(usb + 0x14, 1), byte as u32);
        }
    }

    #[test]
    #[cfg(not(feature = "guest-ohs"))]
    fn remote_transceive_echo_and_usb_are_separate() {
        let mut r = Rig::new(&[]);
        let remote = scif(REMOTE_SCIF);
        let usb = scif(CIV_SCIF);
        for base in [remote, usb] {
            r.w(base, 2, 0); // asynchronous 8N1
            r.w(base + 4, 1, 107);
            r.w(base + 8, 2, 0x30); // TE | RE
        }
        let broadcast = [0xfe, 0xfe, 0, 0xa2, 0, 0x30, 0, 0x50, 0x45, 0x01, 0xfd];
        r.send(remote, &broadcast);
        let mut echoed = Vec::new();
        while r.r(remote + 0x1c, 2) & 0x1f != 0 {
            echoed.push(r.r(remote + 0x14, 1) as u8);
        }
        assert_eq!(echoed, broadcast, "the sender must hear every completed byte");
        assert_eq!(r.b.civ_take(), None, "REMOTE is separate from USB (A)");
        r.send(usb, &broadcast);
        let output: Vec<_> = core::iter::from_fn(|| r.b.civ_take()).collect();
        assert_eq!(output, broadcast, "USB output is delivered exactly once");
        assert_eq!(r.r(usb + 0x1c, 2) & 0x1f, 0, "USB has no single-wire echo");
    }

    #[test]
    fn remote_collision_suppresses_echo_then_the_quiet_bus_recovers() {
        let mut r = Rig::new(&[]);
        let remote = scif(REMOTE_SCIF);
        r.w(remote, 2, 0);
        r.w(remote + 4, 1, 107);
        r.w(remote + 8, 2, 0x30);
        let bt = r.b.soc.dev.scif[REMOTE_SCIF].byte_time_ns();
        // An external sender overlaps our byte: the real CI-V collision
        // detector must not get a successful copy of its own byte back.
        assert!(r.b.soc.dev.scif[REMOTE_SCIF].rx_push(r.t, 0x11));
        r.w(remote + 0x0c, 1, 0xfe);
        r.run(r.t + bt);
        assert_eq!(r.r(remote + 0x1c, 2) & 0x1f, 1);
        assert_eq!(r.r(remote + 0x14, 1), 0x11);
        // Firmware may retry after the line becomes quiet; echo resumes.
        r.send(remote, &[0xfe]);
        assert_eq!(r.r(remote + 0x1c, 2) & 0x1f, 1);
        assert_eq!(r.r(remote + 0x14, 1), 0xfe);
    }

    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn idle_pins_read_as_in_qemu() {
        let mut r = Rig::new(&[]);
        assert_eq!(r.r(PPR, 2) & 0x20, 0x20, "P0_5: the sub CPU is ready");
        assert_eq!(r.r(PPR + 4, 2), 0x23, "P1: SCL, SDA released; PWRK up");
        assert_eq!(r.r(PPR + 12, 2), 0x1, "P3_0 CBSY");
        assert_eq!(r.r(PPR + 16, 2), 0x900, "P4_8 UDBSY, P4_11");
        assert_eq!(r.r(PPR + 20, 2), 0x10, "P5_4: no reply waiting");
    }

    #[test]
    // The instant model; cold-power's timed one is `cold_tests`.
    #[cfg(not(feature = "cold-power"))]
    fn cs1_and_cs2() {
        let mut r = Rig::new(&[]);
        assert_eq!(r.r(CS1_BASE + 0x7ec, 4), 0x6d6f_6349);
        assert_eq!(r.r(CS2_BASE + 0xa, 1) & !4, 0, "the DV DSP is held in reset");
        r.w(CS2_BASE, 1, cpld::DSP_NRESET as u32);
        #[cfg(not(feature = "dsp-c5517"))]
        assert_eq!(r.r(CS2_BASE + 0xa, 1) & !4, 0x2, "status follows reset release");
        #[cfg(feature = "dsp-c5517")]
        {
            assert_eq!(r.r(CS2_BASE + 0xa, 1) & !4, 0, "missing native image cannot produce status");
            assert!(r.b.parts.dsp.native_fault().is_some());
        }
        r.w(CS2_BASE + 0x2, 1, 0x19);
        r.w(CS2_BASE + 0xc, 1, 0x40);
        assert_eq!(r.r(CS2_BASE + 0x8, 1), 0x3e);
    }

    /// The sub CPU's transaction as main's driver runs it (QEMU's trace at
    /// 1.2047 s), through SCIF3 and port 0/5 pins.
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn sub_cpu_transaction_through_scif3_and_the_lines() {
        let mut r = Rig::new(&[]);
        // SCIF3 clocked synchronous, BRR 7; P5_3 and P5_5 outputs.
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 0x04, 1, 7);
        // Idle request/send-now and released NRST before enabling outputs.
        r.w(PSR + 20, 4, 0x0068_0068);
        r.w(PM + 20, 2, 0x716);
        r.sub_mux_idle();
        assert_eq!(r.r(PPR, 2) & 0x20, 0x20);
        r.w(PSR + 20, 4, 0x0020_0000); // request
        assert_eq!(r.r(PPR, 2) & 0x20, 0, "acknowledged");
        r.sub_mux_send(true);
        r.w(SCIF3 + 0x08, 2, 0x20); // TE
        r.send(SCIF3, &[0xfc, 0x06, 0x78, 0xfe]);
        r.w(SCIF3 + 0x08, 2, 0);
        r.sub_mux_send(false);
        r.w(PSR + 20, 4, 0x0020_0020); // release
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0x10);
        r.run(r.t + crate::subcpu::LOOP_NS);
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0, "a reply waits");
        r.w(PSR + 20, 4, 0x0008_0000); // send now
        let mut got = Vec::new();
        for _ in 0..200 {
            r.w(SCIF3 + 0x08, 2, 0x10); // RE: clock a byte in
            r.run(r.t + 10_000);
            r.w(SCIF3 + 0x08, 2, 0);
            while r.r(SCIF3 + 0x1c, 2) & 0x1f != 0 {
                got.push(r.r(SCIF3 + 0x14, 1) as u8);
            }
            let fsr = r.r(SCIF3 + 0x10, 2);
            r.w(SCIF3 + 0x10, 2, fsr & !0x03);
            if got.last() == Some(&0xfe) {
                break;
            }
        }
        assert_eq!(got.len(), 55, "{got:x?}");
        assert_eq!(&got[5..11], b"210E00");
        assert_eq!(&got[11..17], b"100E00", "secondary display identity, including suffix");
        assert!(r.b.stats.sub_reply_ns.is_some());
        r.w(PSR + 20, 4, 0x0008_0008); // P5_3 high releases end handler
        assert_eq!(r.r(PPR, 2) & 0x20, 0x20, "ready again");
    }

    /// Main sends its block by DMA (ch15 into FTDR), which the board does
    /// not see as an access: the frame must still count when the request
    /// is let go straight after TEND.
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn a_frame_sent_by_dma_is_answered() {
        let mut r = Rig::new(&[]);
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 0x04, 1, 7);
        r.w(PSR + 20, 4, 0x0068_0068); // NRST released too
        r.w(PM + 20, 2, 0x716);
        r.sub_mux_idle();
        r.w(PSR + 20, 4, 0x0020_0000); // request
        r.sub_mux_send(true);
        r.w(SCIF3 + 0x08, 2, 0x20);
        for b in [0xfc, 0x06, 0x78, 0xfe] {
            // Into FTDR past the board, as the DMAC writes it.
            let t = r.t;
            let (mut bus, mut peers) = r.b.parts.bus(&mut r.m);
            r.b.soc.write(&at(t), SCIF3 + 0x0c, 1, b, &mut bus, &mut peers);
            r.t += 10_000;
        }
        // TEND, then the release, with no timer event in between: stock
        // stops TE and hands P5_3 back first.
        r.w(SCIF3 + 0x08, 2, 0);
        r.sub_mux_send(false);
        r.w(PSR + 20, 4, 0x0020_0020);
        r.run(r.t + crate::subcpu::LOOP_NS);
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0, "a reply waits");
    }

    /// Withhold timer service while MAIN polls ACK, as a late EL2 timer
    /// under rendering/network load can do. Both driver styles use the
    /// same pending offer and 55..199 us service delays (200 us budget).
    /// These are synthetic transactions, not execution of either firmware.
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn sub_ack_polls_service_due_work_under_load_for_cpu_and_dma_sends() {
        for dma in [false, true] {
            let mut r = Rig::new(&[]);
            r.w(SCIF3, 2, 0x80);
            r.w(SCIF3 + 4, 1, 7);
            r.w(PSR + 20, 4, 0x0068_0068);
            r.w(PM + 20, 2, 0x716);
            r.sub_mux_idle();
            for frame in 0..250 {
                // A receive-only ADC notification leaves an offer pending.
                assert!(r.b.parts.sub.set_pa_temperatures([frame + 1, 200, 300]));
                r.run(r.t + crate::subcpu::LOOP_NS);
                assert_eq!(r.r(PPR + 20, 2) & 0x10, 0);
                r.w(PSR + 20, 4, 0x0020_0000);
                let requested = r.t;
                assert_eq!(r.r(PPR, 2) & 0x20, 0x20, "offer yields; no premature ACK");
                r.t += [55_000, 80_000, 160_000, 199_000][frame as usize % 4];
                // The physical timer has deliberately not serviced the peer.
                assert_eq!(r.b.soc.dev.gpio.fast_read(0x200, r.t).unwrap() & 0x20, 0x20);
                assert_eq!(r.b.fast_access(r.t, PPR, false, 0), None,
                    "ACK polls must not bypass companion service");
                assert_eq!(r.r(PPR, 2) & 0x20, 0,
                    "frame {frame}, dma={dma}: due ACK before the 200 us deadline");
                assert!(r.t - requested < 200_000);
                r.sub_mux_send(true);
                r.w(SCIF3 + 8, 2, 0x20);
                let wire = [0xfc, 0x06, 0x20, 0xfe];
                if dma {
                    for b in wire {
                        // Like DMA15, write FTDR through Soc, past Board.
                        let (mut bus, mut peers) = r.b.parts.bus(&mut r.m);
                        r.b.soc.write(&at(r.t), SCIF3 + 0x0c, 1, b, &mut bus, &mut peers);
                        r.t += 10_000;
                    }
                } else { r.send(SCIF3, &wire.map(|b| b as u8)); }
                r.w(SCIF3 + 8, 2, 0); // TEND/MTU4 completion has stopped TE
                r.sub_mux_send(false);
                r.w(PSR + 20, 4, 0x0020_0020);
            }
            assert_eq!((r.b.parts.sub.frames, r.b.parts.sub.dropped), (250, 0));
            assert_eq!(r.b.parts.sub.tx.count(tx_guard::GuestTxKind::SubCpu), 0);
            #[cfg(feature = "ohs-store-log")]
            {
                let c = &r.b.sub_link_probe.counts;
                assert_eq!((c.windows, c.acked, c.caught_up), (250, 250, 250));
                assert_eq!(c.model_late + c.guest_protocol + c.unexplained, 0);
            }
        }
    }

    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn sub_ack_poll_does_not_ack_a_request_during_an_active_reply() {
        let mut r = Rig::new(&[]);
        r.w(PSR + 20, 4, 0x0068_0068);
        r.w(PM + 20, 2, 0x716);
        assert!(r.b.parts.sub.set_pa_temperatures([100, 200, 300]));
        r.run(crate::subcpu::LOOP_NS);
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0);
        r.w(PSR + 20, 4, 0x0008_0000); // send-now low, reply still in flight
        r.w(PSR + 20, 4, 0x0020_0000);
        r.t += 1_000_000;
        assert_eq!(r.r(PPR, 2) & 0x20, 0x20, "a busy reply must still refuse the request");
        assert_eq!(r.b.parts.sub.frames, 0);
    }

    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn unarmed_scif3_re_poisons_one_request_then_a_correct_main_recovers() {
        let mut r = Rig::new(&[]);
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 4, 1, 7);
        r.w(PSR + 20, 4, 0x0068_0068); // NRST released too
        r.w(PM + 20, 2, 0x716);
        r.sub_mux_idle();
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0x10, "no offer");
        r.w(SCIF3 + 8, 2, 0x10); // mistaken RE with nothing armed
        r.run(r.t + 20_000);
        r.w(SCIF3 + 8, 2, 0);
        assert!(r.b.soc.dev.scif[3].rx_idle > 0);
        for (byte, expected) in [(0x01, None), (0x02, Some(245_000_000))] {
            r.w(PSR + 20, 4, 0x0020_0000);
            assert_eq!(r.r(PPR, 2) & 0x20, 0, "ACK even for the poisoned frame");
            r.sub_mux_send(true);
            r.w(SCIF3 + 8, 2, 0x20);
            r.send(SCIF3, &[0xfc, 0, byte, 0x45, 0, 0, 0, 0xfe]);
            r.w(SCIF3 + 8, 2, 0);
            r.sub_mux_send(false);
            r.w(PSR + 20, 4, 0x0020_0020);
            r.run(r.t + crate::subcpu::LOOP_NS);
            assert_eq!(crate::receiver_words::rf_hz(&r.b.parts.sub, 0), expected);
        }
        assert_eq!(r.b.parts.sub.dropped, 1);
        // With P5_3 high while idle and no unarmed RE, requests continue to apply.
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0x10);
        assert_eq!(r.b.parts.sub.frames, 1);
    }

    /// OHS9700's #53 `scif3_p5_3_to_scif` and `scif3_sync_init` set PMC5
    /// alone. With PFCAE5/PFCE5/PFC5 clear that is port 5's 1st
    /// alternative (TXOUT2M/TXOUT2P/TXOUT1P, LVDS), not SCIF3, and with
    /// PIPC5 clear PM5 still says SCK3's pin is an input: nothing reaches
    /// the SUB. hv delivered the frame anyway until 15 Dec 2026.
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn a_request_through_pmc5_alone_never_reaches_the_sub() {
        let mut r = Rig::new(&[]);
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 4, 1, 7);
        r.w(SCIF3 + 0x20, 2, 3); // SPTR: TxD high while TE is clear
        r.w(PSR + 20, 4, 0x0068_0068);
        r.w(PM + 20, 2, 0x716);
        r.w(PMC + 20, 2, 0x0014);
        let frame = [0xfc, 0, 0x02, 0x45, 0, 0, 0, 0xfe];
        for stock in [false, true] {
            if stock { r.sub_mux_idle(); }
            r.w(PSR + 20, 4, 0x0020_0000);
            assert_eq!(r.r(PPR, 2) & 0x20, 0, "the handshake is plain port pins either way");
            if stock { r.sub_mux_send(true) } else { r.w(PMC + 20, 2, 0x001c) }
            r.w(SCIF3 + 8, 2, 0x20);
            r.send(SCIF3, &frame);
            r.w(SCIF3 + 8, 2, 0);
            if stock { r.sub_mux_send(false) } else { r.w(PMC + 20, 2, 0x0014) }
            r.w(PSR + 20, 4, 0x0020_0020);
            r.run(r.t + crate::subcpu::LOOP_NS);
            let want = stock.then_some(245_000_000);
            assert_eq!(crate::receiver_words::rf_hz(&r.b.parts.sub, 0), want, "stock mux: {stock}");
        }
        assert_eq!(r.b.stats.sub_unmuxed, frame.len() as u64);
    }

    /// Collect a pending reply with send-now (P5_3 as a port, low), and
    /// leave send-now low. Returns the bytes MAIN received.
    #[cfg(not(feature = "subcpu-real"))]
    fn collect_leaving_send_now_low(r: &mut Rig) -> Vec<u8> {
        assert!(r.b.parts.sub.set_pa_temperatures([100, 200, 300]));
        r.run(r.t + crate::subcpu::LOOP_NS);
        assert_eq!(r.r(PPR + 20, 2) & 0x10, 0, "an offer");
        r.w(PSR + 20, 4, 0x0008_0000); // send now
        let mut got = Vec::new();
        for _ in 0..100 {
            r.w(SCIF3 + 8, 2, 0x10);
            r.run(r.t + 10_000);
            r.w(SCIF3 + 8, 2, 0);
            while r.r(SCIF3 + 0x1c, 2) & 0x1f != 0 {
                got.push(r.r(SCIF3 + 0x14, 1) as u8);
            }
            let fsr = r.r(SCIF3 + 0x10, 2);
            r.w(SCIF3 + 0x10, 2, fsr & !0x03);
            if got.last() == Some(&0xfe) { break; }
        }
        got
    }

    /// What the SUB sees on P5_3 is the pin, not the latch. Handing P5_3
    /// to TxD3 with its latch still low is a send-now release if TxD3
    /// drives high (stock's SCSPTR = 3 with TE clear), and not one if
    /// SCSPTR has it drive low; the latch's own rise while TxD3 owns the
    /// pin reaches nothing.
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn the_sub_sees_p5_3_as_the_pin_mux_drives_it() {
        for sptr in [3, 2] {
            let mut r = Rig::new(&[]);
            r.w(SCIF3, 2, 0x80);
            r.w(SCIF3 + 4, 1, 7);
            r.w(SCIF3 + 0x20, 2, sptr);
            r.w(PSR + 20, 4, 0x0068_0068);
            r.w(PM + 20, 2, 0x716);
            r.sub_mux_idle();
            let got = collect_leaving_send_now_low(&mut r);
            assert_eq!(got.last(), Some(&0xfe), "{got:x?}");
            r.sub_mux_send(true); // latch still low
            r.w(PSR + 20, 4, 0x0008_0008); // the latch rises behind TxD3
            assert_eq!(r.b.sub_p53, sptr & 1 != 0);
            r.w(PSR + 20, 4, 0x0020_0000); // a request
            r.t += 100_000;
            let acked = r.r(PPR, 2) & 0x20 == 0;
            assert_eq!(acked, sptr == 3, "SPTR {sptr:#x}: send-now released by the mux switch");
            r.w(PSR + 20, 4, 0x0020_0020);
        }
    }

    /// With RxD3 not on P5_4 MAIN's receiver shifts in the idle line, and
    /// with SCK3 not on P5_2 the SUB gets no clocks: RE alone then cannot
    /// poison it (compare `unarmed_scif3_re_poisons_...`).
    #[test]
    #[cfg(not(feature = "subcpu-real"))]
    fn receive_needs_sck3_and_rxd3_on_their_pins() {
        let mut r = Rig::new(&[]);
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 4, 1, 7);
        r.w(PSR + 20, 4, 0x0068_0068);
        r.w(PM + 20, 2, 0x716);
        r.sub_mux_idle();
        r.w(PMC + 20, 2, 0x0307); // RxD3 off P5_4 (a port input)
        let got = collect_leaving_send_now_low(&mut r);
        assert!(got.iter().take(10).all(|&b| b == 0xff), "{got:x?}");
        assert!(r.b.stats.sub_unmuxed > 0);
        let mut r = Rig::new(&[]);
        r.w(SCIF3, 2, 0x80);
        r.w(SCIF3 + 4, 1, 7);
        r.w(PSR + 20, 4, 0x0068_0068);
        r.w(PM + 20, 2, 0x716);
        r.sub_mux_idle();
        r.w(PMC + 20, 2, 0x0313); // SCK3 off P5_2
        r.w(SCIF3 + 8, 2, 0x10); // RE with nothing armed
        r.run(r.t + 20_000);
        r.w(SCIF3 + 8, 2, 0);
        r.sub_mux_idle();
        r.w(PSR + 20, 4, 0x0020_0000);
        r.sub_mux_send(true);
        r.w(SCIF3 + 8, 2, 0x20);
        r.send(SCIF3, &[0xfc, 0, 0x02, 0x45, 0, 0, 0, 0xfe]);
        r.w(SCIF3 + 8, 2, 0);
        r.sub_mux_send(false);
        r.w(PSR + 20, 4, 0x0020_0020);
        r.run(r.t + crate::subcpu::LOOP_NS);
        assert_eq!(crate::receiver_words::rf_hz(&r.b.parts.sub, 0), Some(245_000_000), "not poisoned");
        assert_eq!(r.b.parts.sub.dropped, 0);
    }

    #[test]
    #[cfg(not(feature = "frontcpu-real"))]
    fn front_unit_identify_over_scif4() {
        let mut r = Rig::new(&[]);
        // 38400-ish async 8N1: SMR 0, BRR 0x33; TE and RE.
        r.w(SCIF4, 2, 0);
        r.w(SCIF4 + 0x04, 1, 0x33);
        r.w(SCIF4 + 0x08, 2, 0x30);
        r.send(SCIF4, &[0xfe, 0xf0, 0xfd]);
        let mut got = Vec::new();
        for _ in 0..40 {
            r.run(r.t + 1_000_000);
            while r.r(SCIF4 + 0x1c, 2) & 0x1f != 0 {
                got.push(r.r(SCIF4 + 0x14, 1) as u8);
            }
            let fsr = r.r(SCIF4 + 0x10, 2);
            r.w(SCIF4 + 0x10, 2, fsr & !0x03);
        }
        let mut expected = Vec::from([0xfe, 0xf1, 0xfd, 0xfe, 0]);
        expected.extend(r.b.parts.fp.report());
        expected.push(0xfd);
        assert_eq!(got, expected);
        assert!(r.b.stats.fp_booted_ns.is_some());
    }

    /// Gap 18 (15 Dec 2026): front input reached a FreeRTOS port under hv
    /// and not on the radio. With SCIF4 as the hook hands it over (SCR 0x78:
    /// RIE, TE, RE, REIE; BRR 0x33) and RXI4 (239) set up as stock leaves
    /// it but disabled at the distributor, the unit's bytes must wait in
    /// the FIFO with RXI4 pending and no IRQ at the CPU - however long - and
    /// the IRQ come only once the guest enables 239. hv must not hand the
    /// guest a byte by any other road.
    #[test]
    #[cfg(not(feature = "frontcpu-real"))]
    fn front_bytes_wait_in_the_fifo_while_rxi4_is_disabled() {
        let mut r = Rig::new(&[]);
        let (gd, gc) = (map::GIC_DIST_BASE, map::GIC_CPU_BASE);
        r.w(gd + 0x400 + 236, 4, 0x1010_1000); // 237-239 at 0x10
        r.w(gd + 0x800 + 236, 4, 0x0101_0100); // CPU 0
        r.w(gd, 4, 1);
        r.w(gc + 0x04, 4, 0xff);
        r.w(gc, 4, 1);
        r.w(SCIF4, 2, 0);
        r.w(SCIF4 + 0x04, 1, 0x33);
        r.w(SCIF4 + 0x08, 2, 0x78);
        r.send(SCIF4, &[0xfe, 0xf0, 0xfd]);
        for _ in 0..40 {
            r.run(r.t + 1_000_000);
            assert!(!r.b.irq_line(), "RXI4 disabled: no IRQ");
        }
        assert_ne!(r.r(SCIF4 + 0x1c, 2) & 0x1f, 0, "the answer waits in the FIFO");
        assert_ne!(r.r(gd + 0x200 + 28, 4) & 1 << 15, 0, "RXI4 pending at the distributor");
        assert_eq!(r.r(gc + 0x18, 4), 1023, "and not the highest pending: it is off");
        r.w(gd + 0x100 + 28, 4, 1 << 15);
        assert!(r.b.irq_line(), "enabled: the IRQ, the line being high");
    }

    #[test]
    #[cfg(not(feature = "frontcpu-real"))]
    fn p5_6_holds_front_in_reset_without_resetting_the_sub_link() {
        let mut r = Rig::new(&[]);
        for b in [0xfe, 0xf0, 0xfd] { r.b.parts.fp.cpu_write(0, b); }
        assert!(r.b.parts.fp.booted());
        r.w(PSR + 20, 4, 0x0040_0000); // low latch while still input
        r.w(PM + 20, 2, 0xffbf); // P5_6 output, assert FRES
        assert!(!r.b.parts.fp.booted());
        for b in [0xfe, 0xf0, 0xfd] { r.b.parts.fp.cpu_write(r.t, b); }
        assert_eq!(r.b.parts.fp.next_event_ns(), None);
        let sub = r.b.parts.sub.frames;
        r.w(PSR + 20, 4, 0x0040_0040); // release FRES
        for b in [0xfe, 0xf0, 0xfd] { r.b.parts.fp.cpu_write(r.t, b); }
        assert!(r.b.parts.fp.booted());
        assert!(r.b.parts.fp.next_event_ns().is_some());
        assert_eq!(r.b.parts.sub.frames, sub);
    }

    /// A boot-time EEPROM read as main bit-bangs it: SCL by PSR1, SDA by
    /// PMSR1 (open drain), SDA read from PPR1.
    #[test]
    fn eeprom_read_by_bitbanging_p1() {
        let mut img = std::vec![0xffu8; 4 * eeprom::HALF];
        img[3 * eeprom::HALF + 0xfe40..3 * eeprom::HALF + 0xfe50].copy_from_slice(b"SX3913 V5.41-E00");
        let mut r = Rig::new(&img);
        const PMSR1: u32 = map::GPIO_BASE + 0x800 + 4;
        // P1_0, P1_1 latched low; PM1 bit 0 output; SDA released (PM bit 1).
        r.w(PSR + 4, 4, 0x0003_0001);
        r.w(PM + 4, 2, 0xfffe);
        let scl = |r: &mut Rig, h: bool| r.w(PSR + 4, 4, 0x0001_0000 | h as u32);
        let sda = |r: &mut Rig, h: bool| r.w(PMSR1, 4, 0x0002_0000 | (h as u32) << 1);
        let bit_out = |r: &mut Rig, b: bool| {
            sda(r, b);
            scl(r, true);
            scl(r, false);
        };
        let byte_out = |r: &mut Rig, v: u8| -> bool {
            for i in (0..8).rev() {
                bit_out(r, v >> i & 1 != 0);
            }
            sda(r, true);
            scl(r, true);
            let ack = r.r(PPR + 4, 2) & 2 == 0;
            scl(r, false);
            ack
        };
        let byte_in = |r: &mut Rig, ack: bool| -> u8 {
            sda(r, true);
            let mut v = 0;
            for _ in 0..8 {
                scl(r, true);
                v = v << 1 | ((r.r(PPR + 4, 2) >> 1) & 1) as u8;
                scl(r, false);
            }
            bit_out(r, !ack);
            v
        };
        let start = |r: &mut Rig| {
            sda(r, true);
            scl(r, true);
            sda(r, false);
            scl(r, false);
        };
        start(&mut r);
        assert!(byte_out(&mut r, 0x53 << 1));
        assert!(byte_out(&mut r, 0xfe) && byte_out(&mut r, 0x40));
        start(&mut r);
        assert!(byte_out(&mut r, 0x53 << 1 | 1));
        let got: Vec<u8> = (0..16).map(|i| byte_in(&mut r, i < 15)).collect();
        assert_eq!(got, b"SX3913 V5.41-E00");
    }

    /// Both paths of one access: `fast_access` on `fast` when it takes it,
    /// `read`/`write` on `slow` always. The read value of each.
    fn both(slow: &mut Rig, fast: &mut Rig, write: bool, addr: u32, size: u8, v: u32) -> (u32, u32) {
        let t = slow.t;
        fast.t = t;
        let short = if Board::fast_candidate(addr) { fast.b.fast_access(t, addr, write, v) } else { None };
        if write {
            slow.w(addr, size, v);
            if short.is_none() {
                fast.w(addr, size, v);
            }
            (0, 0)
        } else {
            (slow.r(addr, size), short.unwrap_or_else(|| fast.r(addr, size)))
        }
    }

    /// Every port register and the bit-banged bus's counts, both boards.
    fn same_state(slow: &mut Rig, fast: &mut Rig, when: &str) {
        for g in [0x000, 0x200, 0x300, 0x400] {
            for n in 0..rza1::gpio::PORTS as u32 {
                let a = map::GPIO_BASE + g + 4 * n;
                assert_eq!(fast.r(a, 2), slow.r(a, 2), "{a:#x} {when}");
            }
        }
        let (s, f) = (&slow.b.stats, &fast.b.stats);
        assert_eq!((f.i2c_bitbang_bytes, f.i2c_bitbang_ns), (s.i2c_bitbang_bytes, s.i2c_bitbang_ns), "{when}");
        assert_eq!((fast.b.parts.i2c_pins.starts, fast.b.parts.i2c_pins.bytes), (slow.b.parts.i2c_pins.starts, slow.b.parts.i2c_pins.bytes));
    }

    /// The firmware's own bit-banging, as QEMU recorded it: every GPIO access
    /// of the reference boot (tools/gpio_trace.py; private, so skipped
    /// where absent), through the short path and through the ordinary one
    /// on two boards with the reference's EEPROM image. Every read must be
    /// the same on both, every PPR1 read (SDA, the EEPROM's bits) must be
    /// QEMU's, and the port registers and the bus must agree throughout.
    #[test]
    fn fast_path_replays_qemus_bitbang_trace() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../private/ic9700/");
        let (Ok(trace), Ok(img)) = (std::fs::read(std::format!("{dir}gpio-trace.bin")), std::fs::read(std::format!("{dir}eeprom.img"))) else {
            std::eprintln!("skipped: no private/ic9700/gpio-trace.bin or eeprom.img (tools/gpio_trace.py)");
            return;
        };
        let (mut slow, mut fast) = (Rig::new(&img), Rig::new(&img));
        let (mut ppr1, mut short) = (0u64, 0u64);
        for (i, rec) in trace.chunks_exact(8).enumerate() {
            let (write, size) = (rec[0] != 0, rec[1]);
            let addr = map::GPIO_BASE + u16::from_le_bytes([rec[2], rec[3]]) as u32;
            let v = u32::from_le_bytes([rec[4], rec[5], rec[6], rec[7]]);
            slow.t = i as u64 * 250;
            let before = fast.b.stats.gpio_short;
            let (s, f) = both(&mut slow, &mut fast, write, addr, size, v);
            short += fast.b.stats.gpio_short - before;
            assert_eq!(f, s, "access {i}: {} {addr:#x}", if write { "write" } else { "read" });
            if !write && addr == PPR + 4 {
                assert_eq!(s, v, "access {i}: PPR1 as QEMU read it");
                ppr1 += 1;
            }
            if i % 100_000 == 0 {
                same_state(&mut slow, &mut fast, &std::format!("after access {i}"));
            }
        }
        same_state(&mut slow, &mut fast, "at the end");
        let n = trace.len() as u64 / 8;
        std::eprintln!("{n} accesses, {short} short, {ppr1} PPR1 reads, {} bytes bit-banged", slow.b.stats.i2c_bitbang_bytes);
        assert!(short * 10 > n * 9, "the short path took {short} of {n}");
        assert!(slow.b.stats.i2c_bitbang_bytes > 140_000);
    }

    /// The same comparison with random traffic, where the trace has none:
    /// writes to every port register group (the sub CPU's port 5 and port
    /// 10's serial bus among them), masked writes moving several pins at
    /// once, and reads of every port's pins.
    #[test]
    fn fast_path_matches_on_random_gpio_traffic() {
        let mut img = std::vec![0u8; 4 * eeprom::HALF];
        for (i, b) in img.iter_mut().enumerate() {
            *b = (i * 7 + i / 251) as u8;
        }
        let (mut slow, mut fast) = (Rig::new(&img), Rig::new(&img));
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let groups = [0x000, 0x100, 0x200, 0x300, 0x400, 0x700, 0x800, 0x900];
        for i in 0..300_000u64 {
            let r = rnd();
            slow.t = i * 300;
            let port = if r & 3 != 0 { 1 } else { [0, 5, 10, 2][(r >> 2) as usize & 3] };
            let addr = map::GPIO_BASE + groups[(r >> 8) as usize % groups.len()] + 4 * port;
            let bits = if r & 0x30 != 0 { (r >> 16) as u32 & 3 } else { (r >> 16) as u32 & 0xffff };
            let v = if r & 0x40 != 0 { bits << 16 | ((r >> 40) as u32 & bits) } else { bits };
            let write = r & 0x80 != 0;
            let (s, f) = both(&mut slow, &mut fast, write, addr, 4, v);
            assert_eq!(f, s, "step {i}: {addr:#x}");
            if i % 10_000 == 0 {
                same_state(&mut slow, &mut fast, &std::format!("after step {i}"));
            }
        }
        same_state(&mut slow, &mut fast, "at the end");
        assert_eq!(fast.b.stats.port10_words, slow.b.stats.port10_words);
        assert!(fast.b.stats.gpio_short > 100_000);
    }
}

// The radio's clock for hv's network time (hv's netclock.rs). Down here so
// that no line above moves.
impl Board {
    /// The real-time clock the firmware reads its date and time from.
    pub fn rtc(&mut self) -> &mut parts::rx8803::Rx8803 {
        &mut self.parts.rtc
    }
}

#[cfg(feature="usb-gps")]
impl Board {
    pub fn set_gps(&mut self,_now_ns:u64,_host_us:u64,s:gps::Snapshot) {self.gps.update(s);}
    pub fn gps_room(&self)->usize {self.gps.room()}
    pub fn gps_feed(&mut self,ctx:&Ctx,mem:&mut dyn GuestMem,bytes:&[u8])->usize {self.gps_service(ctx,mem);let n=self.gps.feed(bytes);self.gps_service(ctx,mem);n}
    fn gps_service(&mut self,ctx:&Ctx,mem:&mut dyn GuestMem) {
        use crate::gps::{DATA_SCIF,DATA_FUNCTION,GPS_WEATHER};
        let mut function=[0xff];
        let enabled=mem.read(DATA_FUNCTION,&mut function).is_ok()&&function[0]==GPS_WEATHER;
        let s=&mut self.soc.dev.scif[DATA_SCIF];
        if self.gps.enable(enabled) {s.rx_discard();}

        let mut pushed=false;
        while enabled && s.rx_backlog()<32 {
            let Some(b)=self.gps.take() else {break;};
            s.rx_push(ctx.now_ns,b);pushed=true;
        }
        if pushed {self.soc.touch(scif(DATA_SCIF),ctx,mem,&mut self.parts);}
    }
}

// The LAN cable lends only frames and its link partner. All IP and RS-BA1
// state stays in the guest's stock firmware.
#[cfg(feature = "ethernet")]
impl Board {
    pub fn lan_link(&mut self, up: bool) {
        self.parts.phy.regs.set_partner(up.then_some(0x01e1));
    }
    pub fn lan_feed(&mut self, frame: &[u8], mem: &mut dyn GuestMem) -> bool {
        self.soc.dev.ether.receive_frame(frame, &mut hv_core::mmio::Io { mem, irq: &mut self.soc.gic })
    }
    /// ohs9700-relay's diagnostic (notes/fwtry.md): see `rza1::ether::Ether::rx_debug`.
    #[cfg(not(feature = "snapshot"))]
    pub fn lan_rx_debug(&self) -> (u64, u64, u64, u32, u64, u32) {
        self.soc.dev.ether.rx_debug()
    }
    #[cfg(not(feature = "snapshot"))]
    pub fn lan_rx_feed_debug(&self) -> rza1::ether::RxDebug {
        self.soc.dev.ether.last_rx
    }
    /// ohs9700-relay's diagnostic (notes/fwtry.md): see `rza1::ether::Ether::tx_debug`.
    #[cfg(not(feature = "snapshot"))]
    pub fn lan_tx_debug(&self) -> (u64, u64, u64) {
        self.soc.dev.ether.tx_debug()
    }
    /// ohs9700-relay's diagnostic (notes/fwtry.md): see `rza1::ether::Ether::swr_readback_debug`.
    #[cfg(not(feature = "snapshot"))]
    pub fn lan_swr_readback_debug(&self) -> (u32, u32, u32) {
        self.soc.dev.ether.swr_readback_debug()
    }
}

/// A burst is repeated writes to one peripheral address, in bus order.
/// Timer-service timestamp/PC are supplied by the owning hv observer.
#[cfg(any(feature = "tx-trace", feature = "dstargate"))]
fn trace_dma(addr: u32, size: u8, values: &[u32]) {
    for words in values.chunks(30) {
        let mut payload = [0u8; 125];
        payload[..4].copy_from_slice(&addr.to_le_bytes());
        payload[4] = size;
        for (i, value) in words.iter().enumerate() {
            payload[5+i*4..9+i*4].copy_from_slice(&value.to_le_bytes());
        }
        crate::control_trace::emit("dma-store", &payload[..5+words.len()*4]);
    }
}

/// Isolated stock experiment only; ordinary CivStream policy is unchanged.
#[cfg(feature = "tx-trace")]
pub fn trace_body_allowed(body: &[u8]) -> bool {
    matches!(body, [0x1c, 0, 0..=1] | [0x16, 0x47, 0..=2] | [0x14, 0x0a] | [0x16, 0x47]
        | [0x14, 0x0a, 0, 0] | [0x14, 0x0a, 2, 0x55])
        || cfg!(feature = "tx-path") && matches!(body,
            [0x14, 0x0a, 1, 0x28] | [0x1a, 6] | [0x1a, 5, 1, 0x15]
            | [0x1a, 5, 1, 0x15, 0 | 3 | 5])
}

/// cold-power on the whole board: the wires (PWRS, SDPWS, CPLD +0/+2/+8/+c,
/// the BSC) drive src/cold.rs as stock's power session drives them.
#[cfg(all(test, feature = "cold-power"))]
mod cold_tests {
    extern crate std;
    use super::*;
    use crate::cold::{self, COLLAPSE_NS, DSP_BOOT_NS, FPGA_POR_NS, NSTATUS_HIGH_NS, RISE_NS, STREAM_NS};
    use std::{boxed::Box, vec, vec::Vec};

    const MS: u64 = 1_000_000;
    const P2: u32 = map::GPIO_BASE + 2 * 4;
    const PM2: u32 = map::GPIO_BASE + 0x300 + 2 * 4;
    const PSR5: u32 = map::GPIO_BASE + 0x100 + 5 * 4;
    const PM5: u32 = map::GPIO_BASE + 0x300 + 5 * 4;
    const BSC: u32 = 0x3fff_c000;
    const INTERNAL: u32 = 0x2041_0000;

    /// Internal RAM and SDRAM, the two the retention test needs.
    struct Mem { internal: Vec<u8>, sdram: Vec<u8> }
    impl Mem {
        fn new() -> Mem { Mem { internal: vec![0; 0x1000], sdram: vec![0; SDRAM.1 as usize] } }
        fn at(&mut self, a: u32, n: usize) -> Result<&mut [u8], ()> {
            if let Some(o) = a.checked_sub(INTERNAL).map(|o| o as usize).filter(|o| o + n <= 0x1000) {
                return Ok(&mut self.internal[o..o + n]);
            }
            let o = a.checked_sub(SDRAM.0).ok_or(())? as usize;
            self.sdram.get_mut(o..o + n).ok_or(())
        }
    }
    impl GuestMem for Mem {
        fn read(&mut self, a: u32, buf: &mut [u8]) -> Result<(), ()> { buf.copy_from_slice(self.at(a, buf.len())?); Ok(()) }
        fn write(&mut self, a: u32, buf: &[u8]) -> Result<(), ()> { self.at(a, buf.len())?.copy_from_slice(buf); Ok(()) }
    }

    struct Rig { b: Board, m: Mem, t: u64 }
    impl Rig {
        fn new() -> Rig {
            let mut b = Board::new(&[], 1_763_800_000, &[]);
            b.soc.ungate_all();
            Rig { b, m: Mem::new(), t: 0 }
        }
        fn w(&mut self, addr: u32, size: u8, v: u32) { self.b.write(&Ctx { now_ns: self.t }, addr, size, v, &mut self.m).expect("modelled"); }
        fn r(&mut self, addr: u32, size: u8) -> u32 { self.b.read(&Ctx { now_ns: self.t }, addr, size, &mut self.m).expect("modelled").0 }
        fn run(&mut self, until: u64) {
            while let Some(t) = self.b.next_event_ns().filter(|&t| t <= until) {
                self.t = self.t.max(t);
                self.b.run_due(&Ctx { now_ns: self.t }, &mut self.m);
            }
            self.t = until;
            self.b.run_due(&Ctx { now_ns: self.t }, &mut self.m);
        }
        /// Stock's P4: P2 = 0x7024 and P2_2 an output (RC, 201006c0).
        fn pwrs(&mut self, high: bool) {
            self.w(P2, 2, if high { 0x7024 } else { 0x7020 });
            self.w(PM2, 2, 0xfffb);
        }
        fn c8(&mut self) -> u8 { self.r(CS2_BASE + 8, 1) as u8 & 0x38 }
    }

    /// G10 + G2: stock's P11/P12 order on a cold radio. The FPGA answers
    /// nothing until PWRS and its POR, configures 2.052 s after the gate,
    /// survives a PWRS blip, and is blank after a real drop.
    #[test]
    fn pwrs_powers_the_fpga_and_a_long_drop_unconfigures_it() {
        let mut r = Rig::new();
        r.w(CS2_BASE + 2, 1, 0x19);
        r.run(50 * MS);
        assert_eq!(r.c8(), 0, "PWRS still low: the FPGA is unpowered");
        r.pwrs(true);
        let on = r.t;
        r.run(on + RISE_NS + FPGA_POR_NS + NSTATUS_HIGH_NS - 1);
        assert_eq!(r.c8(), 0);
        r.run(on + RISE_NS + FPGA_POR_NS + NSTATUS_HIGH_NS);
        assert_eq!(r.c8(), 0x10, "nSTATUS after the rails, POR and 405 us");
        r.w(CS2_BASE + 0xc, 1, 0x40);
        let gate = r.t;
        r.run(gate + STREAM_NS - MS);
        assert_eq!(r.c8(), 0x10, "still streaming");
        r.run(gate + STREAM_NS + MS);
        assert_eq!(r.c8(), 0x38, "CONF_DONE and C8[3]");
        r.w(CS2_BASE + 0xc, 1, 0);
        assert!(r.b.stats.fpga_config_ns.is_some());
        // A 50 ms blip: the rails never went down.
        r.pwrs(false);
        r.run(r.t + 50 * MS);
        r.pwrs(true);
        r.run(r.t + 10 * MS);
        assert_eq!((r.c8(), r.b.cold.rails.short_drops), (0x38, 1));
        // A real drop, timed by the board's own event.
        r.pwrs(false);
        let off = r.t;
        r.run(off + COLLAPSE_NS + MS);
        assert_eq!(r.b.cold.rails.epoch, 1);
        assert_eq!(r.c8(), 0);
        r.run(off + 2_000 * MS);
        r.pwrs(true);
        r.run(r.t + 100 * MS);
        assert_eq!(r.c8(), 0x10, "powered, unconfigured: stock must stream it again");
        assert_eq!(r.b.cold.rails.last_dwell_ns, Some(2_000 * MS));
    }

    /// G5: the DSP's status (its request line) only after its own boot,
    /// and only if Cc[7] gave it IC331 for the whole of it.
    #[test]
    fn the_dsp_reports_after_its_boot_with_the_bus() {
        let mut r = Rig::new();
        r.pwrs(true);
        r.run(RISE_NS + MS);
        let release = |r: &mut Rig| {
            r.w(CS2_BASE + 0xc, 1, 0x80);
            r.w(CS2_BASE, 1, 0x30); // C0[5] nRESET released, C0[3] clear
        };
        release(&mut r);
        let t = r.t;
        r.run(t + DSP_BOOT_NS - MS);
        assert_eq!(r.r(CS2_BASE + 0xa, 1) as u8 & cpld::DSP_REQUEST, 0, "still loading from IC331");
        r.run(t + DSP_BOOT_NS);
        assert_ne!(r.r(CS2_BASE + 0xa, 1) as u8 & cpld::DSP_REQUEST, 0, "status queued");
        // Reset, release again, and take the bus back half-way.
        r.w(CS2_BASE, 1, 0x10);
        release(&mut r);
        r.run(r.t + DSP_BOOT_NS / 2);
        r.w(CS2_BASE + 0xc, 1, 0);
        r.run(r.t + 2 * DSP_BOOT_NS);
        assert_eq!(r.b.cold.dsp.state, cold::DspState::Failed);
        assert_eq!(r.r(CS2_BASE + 0xa, 1) as u8 & cpld::DSP_REQUEST, 0);
    }

    struct Disk(Vec<u8>);
    impl rza1::sdcard::BlockDevice for Disk {
        fn blocks(&self) -> u32 { (self.0.len() / 512) as u32 }
        fn read(&mut self, lba: u32, b: &mut [u8; 512]) -> Result<(), ()> { b.copy_from_slice(&self.0[lba as usize * 512..][..512]); Ok(()) }
        fn write(&mut self, lba: u32, b: &[u8; 512]) -> Result<(), ()> { self.0[lba as usize * 512..][..512].copy_from_slice(b); Ok(()) }
        fn read_only(&self) -> bool { false }
    }

    /// G13: the slot's VDD is SDPWS; a WDT drops it with the rest of GPIO.
    #[test]
    fn sdpws_switches_the_card_and_a_watchdog_reset_drops_it() {
        let mut r = Rig::new();
        r.b.soc.dev.sdhi0.insert(Box::leak(Box::new(Disk(vec![0; 2048 * 512]))));
        r.b.soc.dev.sdhi0.set_card_power(false);
        r.w(PSR5, 4, 0x0080_0080);
        r.w(PM5, 2, 0xff7f);
        assert!(r.b.soc.dev.sdhi0.card().unwrap().powered(), "stock's PSR5 0x00800080 (20107e4c)");
        r.w(PSR5, 4, 0x0080_0000);
        assert!(!r.b.soc.dev.sdhi0.card().unwrap().powered());
        r.w(PSR5, 4, 0x0080_0080);
        r.b.main_watchdog_reset();
        assert!(!r.b.soc.dev.sdhi0.card().unwrap().powered());
    }

    /// G11: across a WDT internal RAM keeps everything and the BSC is back
    /// at its reset values; SDRAM survives a short refresh gap and, with a
    /// retention limit, is lost after a long one.
    #[test]
    fn internal_ram_survives_a_watchdog_and_sdram_depends_on_the_refresh_gap() {
        for (gap, limit, lost) in [(40 * MS, Some(64 * MS), false), (100 * MS, Some(64 * MS), true),
                                   (10_000 * MS, None, false)] {
            let mut r = Rig::new();
            r.b.cold.sdram.limit_ns = limit;
            r.m.write(INTERNAL, b"OHSCRUMB").unwrap();
            r.m.write(SDRAM.0 + 0x1000, b"SDRAMDAT").unwrap();
            // G1, the refresh part of it: RTCOR, RTCNT, RTCSR.
            r.w(BSC + 0x10, 4, 0x4c00);
            r.w(BSC + 0x58, 4, 0xa55a_00fa);
            r.w(BSC + 0x50, 4, 0xa55a_0008);
            r.t = 5_000 * MS;
            r.b.main_watchdog_reset();
            assert_eq!(r.b.soc.dev.bsc.read(BSC + 0x10, 4), Some(0x36db_0e00), "BSC reset");
            // MAIN's bus set-up (200fffa4) starts with CMNCR; the refresh
            // gap runs from the first access after the reset.
            r.w(BSC, 4, 0x101b);
            r.t += gap;
            r.w(BSC + 0x50, 4, 0xa55a_0008);
            assert_eq!(r.b.cold.sdram.last_gap_ns, Some(gap));
            let mut buf = [0u8; 8];
            r.m.read(INTERNAL, &mut buf).unwrap();
            assert_eq!(&buf, b"OHSCRUMB", "internal RAM is not refreshed and keeps everything");
            r.m.read(SDRAM.0 + 0x1000, &mut buf).unwrap();
            if lost {
                assert_eq!(buf, [0xef, 0xbe, 0xad, 0xde, 0xef, 0xbe, 0xad, 0xde]);
            } else {
                assert_eq!(&buf, b"SDRAMDAT", "gap {gap} ns, limit {limit:?}");
            }
        }
    }

    /// G10's detector: P4_11 and IRQ3 follow the DC input, not PWRS.
    #[test]
    fn dc_loss_drops_pdv_only() {
        let mut r = Rig::new();
        let ppr4 = map::GPIO_BASE + 0x200 + 4 * 4;
        assert_ne!(r.r(ppr4, 2) & 1 << 11, 0);
        r.pwrs(false);
        assert_ne!(r.r(ppr4, 2) & 1 << 11, 0, "PWRS low: DC is still there");
        r.b.dc_loss(true);
        assert_eq!(r.r(ppr4, 2) & 1 << 11, 0);
        r.b.dc_loss(false);
        assert_ne!(r.r(ppr4, 2) & 1 << 11, 0);
    }
}
