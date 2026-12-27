//! SPIBSC, the SPI multi-I/O bus controller, and the serial NOR flash
//! behind it: external-address-read mode (XIP) for the boot, and SPI
//! operating mode for the firmware's own flash driver, which is what the
//! radio's SD-card updater erases and programs the boot flash with.
//!
//! **XIP** reads never reach this model: the flash window is a stage-2
//! mapping of a RAM copy of the flash, so only register traffic traps.
//! What base.dat does here (QEMU trace in notes/cp15-scan.md): polls
//! CMNSR.TEND, then sets up CMNCR, SSLDR, SPBCR, DRCR, DRCMR, DREAR, DROPR,
//! DRENR, PHYCNT and the PHY offsets for fast read. All of that is storage.
//!
//! **SPI operating mode** is ported from icom-emu hw/rza1/spibsc.c (MIT),
//! the model whose command decoder ran every emulated update so far. A
//! transfer is started by SMCR.SPIE; SMCMR[23:16] is the opcode, SMADR the
//! address, SMENR says which phases go out (CDE bit 14; ADE bits 11:8,
//! 0x7 for 24 bits, 0xf for 32; SPIDE bits 3:0, 0x8/0xc/0xf for 8/16/32
//! data bits). One stretch with SSL asserted is one flash command: the first
//! transfer carries the opcode and address, later ones only data, and the
//! command completes when SSL is released (SMCR.SSLKP clear). Data words go
//! to the flash lowest byte first, so XIP reads return what the firmware
//! had in RAM (its writer compares the flash with its buffer afterwards).
//! NOR semantics: a program ANDs, an erase sets 0xff, and both need the
//! write-enable latch (06 WREN), cleared after successful completion.
//!
//! Commands: 06 WREN, 04 WRDI, 05 RDSR, 01 WRSR, 9F RDID, 03/0B read,
//! 02 page program (wrapping in its 256-byte page), 20 4K erase, D8 64K
//! erase, C7/60 chip erase, and on parts that have one (`FlashPart::cr1`)
//! 35 RDCR, with WRR's second byte writing that register. Anything else
//! reads 0xff and writes nothing.
//!
//! The S25FL127S's Configuration Register 1 starts as it is in a fielded
//! IC-9700: 0x02, QUAD set. The part leaves the factory at 0x00 (FREEZE,
//! QUAD, TBPARM, BPNV, TBPROT and the latency code all clear); the
//! IC-9700's bootstrap reads CR1 and, with QUAD clear, sets it with WRR
//! 00 02, which happens once, the first time Icom boots the radio. QUAD is
//! non-volatile, so every later boot reads it set and writes nothing.
//! Starting at the factory value made every hv start issue that WRR, a
//! status write no real boot makes, in fw_try's flash log and in
//! the companion firmware project's proofs. `CR1_FACTORY` remains for a blank-part test
//! (`Spibsc::set_cr1`). Until 2 December this model answered 35h with
//! 0xff, as QEMU's did, which a part never reads (bit 4 is reserved and
//! reads 0). QUAD and the latency code are non-volatile and rewritable,
//! TBPARM, BPNV and TBPROT one-time (they only ever set), FREEZE volatile.
//!
//! S25FL127S protection is clean-room from Infineon 001-98282 Rev. *K
//! (2022-07-25), sections 8.6.1/2, 9.3, 10.3.7/10, 10.5/6 and 10.9.1.
//! BP/TBPROT protects a contiguous top/bottom fraction. Protected PP/SE
//! changes no bytes and latches P_ERR/E_ERR with WIP and WEL held until
//! CLSR; CLSR leaves WEL set (use WRDI afterwards). Protected bulk erase
//! is ignored without an error. SR1's error bits are read-only on this
//! part, unlike the other parts' QE storage. BPNV makes BP volatile and
//! reloads 111 on reset; its default is off and BP defaults to 000.
//! SRWD blocks WRR only with WP# low and QUAD clear. The board defaults
//! WP# high. FREEZE prevents BP changes until hardware/power reset.
//! These are datasheet behaviours, not measured on the actual part here.
//!
//! **Where this differs from QEMU's** - on purpose, because a test bed for
//! modified firmware must not be kinder than the radio:
//!
//! - **Busy time.** QEMU's flash is never busy. Here an erase or program
//!   holds the status register's WIP bit for the part's typical time
//!   (`FlashPart`), in guest time. Busy Spansion parts also accept RDCR,
//!   CLSR and software RESET. A writer that forgets to
//!   poll WIP, or polls it wrongly, fails here as it would on a radio.
//!   The times are the parts' typical figures rounded; what a writer sees
//!   is that it must wait, and roughly how long an update takes in total
//!   ("Please wait for 15 sec" on the IC-7300 is 37 block erases and about
//!   9,400 pages at these figures).
//! - **The log** is counters and a list of erases kept in the model
//!   (`FlashLog`), not debug output: the hypervisor prints it with the run's
//!   report, so an install can be compared with icom-emu's records
//!   (machines/ic9700/notes/firmware-versions-diff.md).
//!
//! The flash's bytes are the hypervisor's backing for the XIP window
//! (`attach`). The guest may read that window with its caches off, so
//! every change is followed by `clean` over the bytes changed: a dirty line
//! left in the hypervisor's cache would be invisible to a non-cacheable
//! guest read.
//!
//! **Without a flash attached** (SPIBSC1 on the IC-9700 until `attach_ic331`
//! gives it IC331, and any image built without the `net` feature)
//! the status register, WREN/WRDI, WRSR
//! and RDID (`set_flash_id`) still work, and reads and writes of the
//! array do nothing: SMRDR0 reads all ones until a read transfer fills it.
//! That much is the IC-705's: its loader (0x20004300) reads the status
//! register and, with quad enable (40h) clear, sends WREN, polls for WEL,
//! writes 40h and polls for WIP clear - with no status register it waited
//! for WEL for ever. The IC-9700 starts a command-only READ on SPIBSC1
//! for FPGA configuration; the CPLD then clocks the data to the FPGA.
//! Its updater also reads, erases and programs IC331 through SPIBSC1;
//! the board attaches that separate 16 MiB array (notes/ic9700-ic331.md).
//!
//! A status write completes at once (WIP never seen set, WEL cleared), as
//! the IC-705 port's model had it: the busy time that matters to an
//! updater is the erase's and the program's.

use hv_core::mmio::{Ctx, Device, RegFile};

pub const CMNCR: u32 = 0x00;
/// CMNCR bit 5. Icom's IC-9700 code sets it in every manual-mode setting it
/// writes (0x81FFF320 for SPIBSC0, 0x81FFF368 for SPIBSC1) and clears it
/// for XIP (0x017F7300). Taken to be the transmit data phase (CPHAT); the
/// name and meaning are inferred, not read from the RZ/A1H manual.
const CMNCR_DATA_PHASE: u32 = 1 << 5;
/// CMNCR IO3FV (15:14) and MOIIO3 (23:22): what IO3, the S25FL127S's
/// HOLD#/RESET#, is driven to in a 1-bit transfer and between transfers;
/// 00 is "output 0" (inferred encoding: 00 low, 01 high, 10 last bit, 11
/// Hi-Z, the pin then pulled up on the board).
const CMNCR_IO3FV: u32 = 3 << 14;
const CMNCR_MOIIO3: u32 = 3 << 22;
pub const SMCR: u32 = 0x20;
pub const SMCMR: u32 = 0x24;
pub const SMADR: u32 = 0x28;
pub const SMENR: u32 = 0x30;
pub const CMNSR: u32 = 0x48;
/// SPI-mode read data: SMRDR0 and SMRDR1; write data SMWDR0.
pub const SMRDR0: u32 = 0x38;
pub const SMOPR: u32 = 0x2c;
pub const SMRDR1: u32 = 0x3c;
pub const SMWDR0: u32 = 0x40;
/// Transfer end: transfers are instant, so always set.
pub const CMNSR_TEND: u32 = 1 << 0;
/// CMNSR SSLF: SPBSSL is asserted.
pub const CMNSR_SSLF: u32 = 1 << 1;
const DRCR: u32 = 0x0c;
/// DRCR SSLE: in external-address (XIP) mode, keep SPBSSL asserted after a
/// read burst, so a following contiguous read needs no new command.
const DRCR_SSLE: u32 = 1 << 0;
/// DRCR SSLN: writing 1 negates SPBSSL now; reads 0.
const DRCR_SSLN: u32 = 1 << 24;
/// DRCR RCF: writing 1 flushes the read cache; reads 0 (a real IC-9700's
/// DRCR read 0x000F0101 after Icom's 0x000F0301).
const DRCR_RCF: u32 = 1 << 9;
const CMNCR_MD: u32 = 1 << 31;

const SMCR_SPIE: u32 = 1 << 0;
const SMCR_SPIWE: u32 = 1 << 1;
const SMCR_SPIRE: u32 = 1 << 2;
const SMCR_SSLKP: u32 = 1 << 8;
const SMENR_CDE: u32 = 1 << 14;
const SMENR_OCDE: u32 = 1 << 12;

pub const PAGE: usize = 256;
pub const SR_WIP: u8 = 1 << 0;
pub const SR_WEL: u8 = 1 << 1;
pub const SR_BP: u8 = 7 << 2;
pub const SR_E_ERR: u8 = 1 << 5;
pub const SR_P_ERR: u8 = 1 << 6;
pub const SR_SRWD: u8 = 1 << 7;
/// The status register bits WRSR stores: everything but WIP and WEL. QE
/// (40h on the IS25LP128 and EN25Q64) must stick: the IC-705's loader
/// sets it and reads it back (QEMU's 0xbc mask would drop it).
const SR_STORED: u8 = 0xfc;
/// S25FL127S CR1 at the factory, and in a fielded IC-9700 (module docs).
pub const CR1_FACTORY: u8 = 0x00;
pub const CR1_FIELDED: u8 = 0x02;
pub const CR1_BPNV: u8 = 1 << 3;
pub const CR1_TBPROT: u8 = 1 << 5;
const CR1_QUAD: u8 = 1 << 1;
const CR1_FREEZE: u8 = 1;
/// CR1's one-time bits: TBPROT (5), BPNV (3), TBPARM (2).
const CR1_OTP: u8 = 0x2c;
/// CR1's rewritable bits: latency code (7:6), QUAD (1), FREEZE (0).
const CR1_RW: u8 = 0xc3;

/// A serial NOR part: its identity and how long its operations take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct FlashPart {
    /// RDID's three bytes, manufacturer first.
    pub jedec: u32,
    pub page_program_ns: u64,
    pub erase_4k_ns: u64,
    pub erase_64k_ns: u64,
    pub chip_erase_ns: u64,
    /// Initial BP2-0 code (unshifted). S25FL127S only; BPNV overrides it.
    pub bp_power_up: u8,
    /// S25FL127S CR1.BPNV: volatile BP, reset to 111 on every chip reset.
    pub bpnv: bool,
    /// Board's WP# input level. QUAD repurposes this pin as IO2.
    pub wp_high: bool,
}

impl FlashPart {
    /// The IC-7300's IC391, Eon EN25Q64 (8 MiB).
    pub const EN25Q64: FlashPart =
        FlashPart { jedec: 0x1c_7017, page_program_ns: 500_000, erase_4k_ns: 60_000_000, erase_64k_ns: 300_000_000, chip_erase_ns: 30_000_000_000, bp_power_up: 0, bpnv: false, wp_high: true };
    /// Configuration Register 1's power-on value, for parts that have
    /// one (RDCR 35h; WRR's second byte): `None` reads 35h as 0xff.
    pub const fn cr1(&self) -> Option<u8> {
        if self.jedec == FlashPart::S25FL127S.jedec { Some(CR1_FIELDED | if self.bpnv { CR1_BPNV } else { 0 }) } else { None }
    }
    const fn initial_status(&self) -> u8 {
        if self.cr1().is_none() { 0 } else if self.bpnv { SR_BP } else { (self.bp_power_up & 7) << 2 }
    }
    /// The IC-9700's IC181 and IC331, Spansion S25FL127S (16 MiB).
    pub const S25FL127S: FlashPart =
        FlashPart { jedec: 0x01_2018, page_program_ns: 250_000, erase_4k_ns: 130_000_000, erase_64k_ns: 150_000_000, chip_erase_ns: 45_000_000_000, bp_power_up: 0, bpnv: false, wp_high: true };
    /// The IC-705's ISSI IS25LP128 (16 MiB).
    pub const IS25LP128: FlashPart =
        FlashPart { jedec: 0x9d_6018, page_program_ns: 200_000, erase_4k_ns: 45_000_000, erase_64k_ns: 150_000_000, chip_erase_ns: 40_000_000_000, bp_power_up: 0, bpnv: false, wp_high: true };
}

/// What the firmware did to the flash, for the run's report.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FlashLog {
    /// Erases, in order: (address, KiB, guest ns). The first `ERASES`;
    /// `erases` counts them all.
    pub erase_at: [(u32, u16, u64); ERASES],
    pub erases: u32,
    pub page_programs: u32,
    pub bytes_programmed: u64,
    /// One bit per 64 KiB sector that a program touched.
    pub programmed: [u64; 4],
    pub lowest: u32,
    pub highest: u32,
    /// Status register writes, and the last value written.
    pub wrsr: u32,
    pub wrsr_last: u8,
    /// Commands refused: sent while busy, or a program/erase without WEL.
    pub refused_busy: u32,
    /// Manual-mode frames sent with a CMNCR the part cannot take.
    pub garbled: u32,
    pub refused_wel: u32,
    pub first_ns: Option<u64>,
    pub last_ns: u64,
}

pub const ERASES: usize = 256;

/// Opt-in command audit, before busy/WEL/protection rejection. In particular
/// a rejected program still counts. Unknown/state-changing commands fail the
/// read-only proof too. No addresses or payload bytes are retained.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct WriteAudit {
    pub wren: u64,
    pub program: u64,
    pub erase: u64,
    pub register_write: u64,
    pub other: u64,
}

impl WriteAudit {
    pub fn is_read_only(&self) -> bool {
        *self == Self::default()
    }

    fn command(&mut self, opcode: u8) {
        let counter = match opcode {
            0x03 | 0x0b | 0x05 | 0x9f => return,
            0x06 => &mut self.wren,
            0x02 | 0x12 | 0x32 | 0x34 | 0x38 => &mut self.program,
            0x20 | 0x21 | 0x52 | 0xd8 | 0xdc | 0x60 | 0xc7 => &mut self.erase,
            0x01 | 0x31 | 0x11 | 0x17 => &mut self.register_write,
            _ => &mut self.other,
        };
        *counter = counter.saturating_add(1);
    }
}

impl FlashLog {
    const fn new() -> FlashLog {
        FlashLog {
            erase_at: [(0, 0, 0); ERASES],
            erases: 0,
            page_programs: 0,
            bytes_programmed: 0,
            programmed: [0; 4],
            lowest: u32::MAX,
            highest: 0,
            wrsr: 0,
            wrsr_last: 0,
            refused_busy: 0,
            garbled: 0,
            refused_wel: 0,
            first_ns: None,
            last_ns: 0,
        }
    }

    /// Whether the firmware has written the flash at all.
    pub fn touched(&self) -> bool {
        self.erases != 0 || self.page_programs != 0
    }

    fn note(&mut self, now: u64, addr: u32, len: u32) {
        self.first_ns.get_or_insert(now);
        self.last_ns = now;
        self.lowest = self.lowest.min(addr);
        self.highest = self.highest.max(addr + len);
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 4))]
pub struct Spibsc {
    regs: RegFile<0x100>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    flash: Option<&'static mut [u8]>,
    part: FlashPart,
    /// Cache maintenance over changed flash bytes (the host's address and
    /// length), so a guest reading the window uncached sees them.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    clean: fn(usize, usize),
    /// A command is open (SSL asserted).
    ssl: bool,
    cmd: u8,
    addr: u32,
    sr: u8,
    /// Configuration Register 1, on parts with one (`FlashPart::cr1`).
    cr1: u8,
    wp_high: bool,
    /// WRR bytes, applied together on CS# rising (SRWD tests old SR1).
    wrsr_data: [u8; 2],
    rdid_pos: u8,
    prog_bytes: u32,
    /// Guest time at which the operation in progress ends.
    busy_until: u64,
    /// The command was refused (busy): its data goes nowhere.
    ignored: bool,
    /// This SSL frame was sent with a manual-mode CMNCR the part cannot
    /// take (`manual_mode_ok`): it saw no command, and reads give 0x00.
    garbled: bool,
    /// XIP mode with DRCR.SSLE: SPBSSL held asserted after the CPU's last
    /// read from the window (CMNSR.SSLF) until SSLN negates it.
    ssl_extended: bool,
    /// SMRDR0: all ones until a read transfer fills it.
    rdr0: u32,
    pub log: FlashLog,
    audit: Option<WriteAudit>,
}

fn no_clean(_: usize, _: usize) {}

impl Spibsc {
    pub const fn new() -> Spibsc {
        Spibsc {
            regs: RegFile::new(),
            flash: None,
            part: FlashPart::EN25Q64,
            clean: no_clean,
            ssl: false,
            cmd: 0,
            addr: 0,
            sr: 0,
            cr1: 0,
            wp_high: true,
            wrsr_data: [0; 2],
            rdid_pos: 0,
            prog_bytes: 0,
            busy_until: 0,
            ignored: false,
            garbled: false,
            ssl_extended: false,
            rdr0: u32::MAX,
            log: FlashLog::new(),
            audit: None,
        }
    }

    pub const fn with_part(part: FlashPart) -> Spibsc {
        let mut s = Self::new();
        s.part = part;
        s.wp_high = part.wp_high;
        if let Some(cr1) = part.cr1() {
            s.cr1 = cr1;
            s.sr = part.initial_status();
        }
        s
    }

    /// Arm on an idle seeded model, once before a proof. Controller reset
    /// preserves the audit so error recovery cannot hide a command.
    pub fn audit_writes(&mut self) {
        assert!(!self.ssl);
        self.audit = Some(WriteAudit::default());
    }

    pub fn write_audit(&self) -> Option<WriteAudit> {
        self.audit
    }

    /// Put a flash part behind the controller: `bytes` is the XIP window's
    /// backing (its length the part's size, a power of two).
    pub fn attach(&mut self, bytes: &'static mut [u8], part: FlashPart, clean: fn(usize, usize)) {
        debug_assert!(bytes.len().is_power_of_two());
        self.flash = Some(bytes);
        self.part = part;
        self.cr1 = part.cr1().unwrap_or(0);
        self.sr = part.initial_status();
        self.wp_high = part.wp_high;
        self.clean = clean;
    }

    /// Hardware/power reset of flash and controller. Keep the array and
    /// nonvolatile registers, clear controller state and per-boot logging.
    /// BPNV is OTP, so use the *current* CR1, not the initial part defaults.
    pub fn reset(&mut self) {
        let mut reset = Self::with_part(self.part);
        reset.flash = self.flash.take();
        reset.clean = self.clean;
        reset.sr = self.sr;
        reset.cr1 = self.cr1;
        reset.wp_high = self.wp_high;
        reset.audit = self.audit;
        reset.reset_flash(false);
        *self = reset;
    }

    /// MAIN's internal reset does not power-cycle the external flash.
    /// Deassert its controller's SSL and reset only controller registers.
    /// The recovery fixture never resets during a program/erase command.
    pub fn reset_controller(&mut self) {
        self.regs = RegFile::new();
        self.ssl = false;
        self.ssl_extended = false;
        self.rdr0 = u32::MAX;
    }

    fn reset_flash(&mut self, software: bool) {
        let stored = if self.part.cr1().is_some() { SR_SRWD | SR_BP } else { SR_STORED };
        self.sr &= stored;
        if self.part.cr1().is_some() {
            if !software { self.cr1 &= !CR1_FREEZE; }
            if self.cr1 & CR1_BPNV != 0 && (!software || self.cr1 & CR1_FREEZE == 0) {
                self.sr |= SR_BP;
            }
        }
        self.busy_until = 0;
    }

    /// Board wiring/input; high by default. SRWD has no effect in QUAD.
    pub fn set_wp_high(&mut self, high: bool) {
        self.wp_high = high;
    }

    /// The part's JEDEC ID (manufacturer, type, capacity), for RDID, where
    /// no flash is attached or the radio's part is not one of `FlashPart`'s.
    pub fn set_flash_id(&mut self, id: [u8; 3]) {
        self.part.jedec = (id[0] as u32) << 16 | (id[1] as u32) << 8 | id[2] as u32;
    }

    /// Configuration Register 1's value, e.g. `CR1_FACTORY` for a blank
    /// part (on parts without one it is never read).
    pub fn set_cr1(&mut self, v: u8) {
        self.cr1 = v;
    }

    /// The flash's status register as RDSR reads it now.
    pub fn status_at(&self, now: u64) -> u8 {
        self.status(now)
    }

    /// Take the flash back (a chip reset rebuilds the SoC around it).
    pub fn detach(&mut self) -> Option<&'static mut [u8]> {
        self.flash.take()
    }

    pub fn flash(&self) -> Option<&[u8]> {
        self.flash.as_deref()
    }

    fn busy(&self, now: u64) -> bool {
        now < self.busy_until || self.errors() != 0
    }

    fn errors(&self) -> u8 {
        if self.part.cr1().is_some() { self.sr & (SR_P_ERR | SR_E_ERR) } else { 0 }
    }

    fn capacity(&self) -> u32 {
        self.flash.as_ref().map_or_else(|| 1u32.checked_shl(self.part.jedec & 0xff).unwrap_or(1), |f| f.len() as u32)
    }

    /// Rev. *K tables 34/35: BP 001..110 = 1/64..1/2; 111 = all.
    /// Test the whole erase range, not just its command address.
    fn protected(&self, start: u32, len: u32) -> bool {
        let bp = (self.sr & SR_BP) >> 2;
        if self.part.cr1().is_none() || bp == 0 { return false; }
        let size = self.capacity();
        let protected_len = size >> (7 - bp);
        if self.cr1 & CR1_TBPROT != 0 {
            start < protected_len
        } else {
            start.saturating_add(len) > size - protected_len
        }
    }

    fn write_registers(&mut self) {
        let b = self.wrsr_data[0];
        if self.part.cr1().is_none() {
            self.sr = (b & SR_STORED) | (self.sr & SR_WEL);
        } else {
            let c = if self.prog_bytes >= 2 { self.wrsr_data[1] } else { self.cr1 };
            // OTP bits cannot be cleared. Deterministically reject the whole
            // WRR on that error; the datasheet does not promise partial writes.
            let frozen = self.cr1 & CR1_FREEZE != 0;
            let otp = if frozen { CR1_BPNV } else { CR1_OTP };
            if self.cr1 & otp & !c != 0 {
                self.sr |= SR_P_ERR;
                return;
            }
            let writable = SR_SRWD | if frozen { 0 } else { SR_BP };
            self.sr = (self.sr & !writable) | (b & writable);
            if !frozen {
                self.cr1 = (self.cr1 & CR1_OTP) | (c & (CR1_RW | CR1_OTP));
            } else {
                // FREEZE is sticky until hardware/power reset; LC and QUAD
                // remain writable (8.6.2 and 9.3.1).
                self.cr1 = (self.cr1 & !(0xc0 | CR1_QUAD)) | (c & (0xc0 | CR1_QUAD | CR1_BPNV));
            }
        }
        self.log.wrsr += 1;
        self.log.wrsr_last = b;
        self.sr &= !SR_WEL;
    }

    fn status(&self, now: u64) -> u8 {
        if self.busy(now) { self.sr | SR_WIP } else { self.sr & !SR_WIP }
    }

    /// The operation just started takes `ns`; WEL stays set until it ends,
    /// as on the parts, and is cleared then (`settle`).
    fn start_busy(&mut self, now: u64, ns: u64) {
        self.busy_until = now + ns;
    }

    /// WEL clears when an operation ends.
    fn settle(&mut self, now: u64) {
        if self.busy_until != 0 && !self.busy(now) {
            self.busy_until = 0;
            self.sr &= !SR_WEL;
        }
    }

    fn erase(&mut self, now: u64, start: u32, len: u32, ns: u64) {
        if self.protected(start, len) {
            self.sr |= SR_E_ERR;
            return;
        }
        let Some(f) = self.flash.as_deref_mut() else { return };
        let mask = f.len() as u32 - 1;
        let s = (start & mask) as usize;
        let e = (s + len as usize).min(f.len());
        f[s..e].fill(0xff);
        (self.clean)(f.as_ptr() as usize + s, e - s);
        if (self.log.erases as usize) < ERASES {
            self.log.erase_at[self.log.erases as usize] = (s as u32, (len / 1024) as u16, now);
        }
        self.log.erases += 1;
        self.log.note(now, s as u32, len);
        self.start_busy(now, ns);
    }

    /// The opcode and address have just gone out with SSL asserted.
    fn begin(&mut self, now: u64, cmd: u8, addr: u32, have_addr: bool) {
        if let Some(audit) = &mut self.audit {
            audit.command(cmd);
        }
        self.settle(now);
        let size = self.capacity();
        self.cmd = cmd;
        self.addr = addr % size;
        self.rdid_pos = 0;
        self.prog_bytes = 0;
        // Spansion also accepts RDCR, CLSR and RESET while busy.
        let spansion = self.part.cr1().is_some();
        let busy_allowed = cmd == 0x05 || (spansion && matches!(cmd, 0x35 | 0x30 | 0xf0));
        self.ignored = self.busy(now) && !busy_allowed;
        if self.ignored {
            self.log.refused_busy += 1;
            return;
        }
        let wel = self.sr & SR_WEL != 0;
        match cmd {
            0x06 => self.sr |= SR_WEL,
            0x04 => self.sr &= !SR_WEL,
            0x30 if spansion => {
                if self.errors() != 0 { self.busy_until = 0; }
                self.sr &= !(SR_P_ERR | SR_E_ERR);
            }
            0x20 | 0xd8 if have_addr => {
                if !wel {
                    self.log.refused_wel += 1;
                    return;
                }
                let (len, ns) = if cmd == 0x20 { (0x1000, self.part.erase_4k_ns) } else { (0x1_0000, self.part.erase_64k_ns) };
                self.erase(now, self.addr & !(len - 1), len, ns);
            }
            0xc7 | 0x60 => {
                if !wel {
                    self.log.refused_wel += 1;
                    return;
                }
                // BE with any BP is ignored, without E_ERR (10.6.3).
                if !self.protected(0, size) {
                    self.erase(now, 0, size, self.part.chip_erase_ns);
                }
            }
            0x02 | 0x01 if !wel => self.log.refused_wel += 1,
            0x01 if spansion && self.sr & SR_SRWD != 0 && !self.wp_high && self.cr1 & CR1_QUAD == 0 => {
                self.ignored = true;
            }
            _ => {}
        }
    }

    /// A byte from the host to the flash.
    fn data_out(&mut self, now: u64, b: u8) {
        if self.ignored || self.sr & SR_WEL == 0 {
            return;
        }
        match self.cmd {
            0x01 => {
                if let Some(slot) = self.wrsr_data.get_mut(self.prog_bytes as usize) {
                    *slot = b;
                }
                self.prog_bytes += 1;
            }
            0x02 => {
                if self.protected(self.addr, 1) {
                    self.prog_bytes += 1;
                    return;
                }
                let Some(f) = self.flash.as_deref_mut() else { return };
                let a = self.addr as usize;
                f[a] &= b;
                (self.clean)(f.as_ptr() as usize + a, 1);
                let page = self.addr & !(PAGE as u32 - 1);
                self.addr = page | ((self.addr + 1) & (PAGE as u32 - 1));
                if self.prog_bytes == 0 {
                    self.log.note(now, a as u32, PAGE as u32);
                    self.log.programmed[(a >> 22) & 3] |= 1 << ((a >> 16) & 63);
                }
                self.prog_bytes += 1;
            }
            _ => {}
        }
    }

    /// A byte from the flash to the host.
    fn data_in(&mut self, now: u64) -> u8 {
        if self.garbled {
            return 0x00;
        }
        if self.ignored {
            return 0xff;
        }
        match self.cmd {
            0x05 => {
                self.settle(now);
                self.status(now)
            }
            0x35 if self.part.cr1().is_some() => self.cr1,
            0x9f => {
                let id = self.part.jedec;
                let b = [(id >> 16) as u8, (id >> 8) as u8, id as u8];
                let v = b.get(self.rdid_pos as usize).copied().unwrap_or(0);
                self.rdid_pos = self.rdid_pos.saturating_add(1);
                v
            }
            0x03 | 0x0b => match self.flash.as_deref() {
                Some(f) => {
                    let v = f[self.addr as usize];
                    self.addr = (self.addr + 1) % f.len() as u32;
                    v
                }
                None => 0xff,
            },
            _ => 0xff,
        }
    }

    /// SSL released: the command is over. A program or status write
    /// starts the part's busy time now, as the real part starts it at CS#
    /// rising.
    fn end(&mut self, now: u64) {
        if !self.ignored && self.cmd == 0xf0 && self.part.cr1().is_some() {
            self.reset_flash(true);
        }
        if !self.ignored && self.sr & SR_WEL != 0 {
            match self.cmd {
                0x02 if self.prog_bytes > 0 && self.protected(self.addr, 1) => {
                    self.sr |= SR_P_ERR;
                }
                0x02 if self.prog_bytes > 0 => {
                    self.log.page_programs += 1;
                    self.log.bytes_programmed += self.prog_bytes as u64;
                    self.start_busy(now, self.part.page_program_ns);
                }
                // A status write completes at once (module docs).
                0x01 if self.prog_bytes > 0 => self.write_registers(),
                _ => {}
            }
        }
        self.ssl = false;
        self.garbled = false;
    }

    /// A board-side clock owner has completed its borrowed READ stream.
    /// This is separate from DRCR.SSLN (external-address mode); it never
    /// commits or cancels a pending program/erase/register write.
    pub fn finish_external_read(&mut self, now_ns: u64) {
        if self.ssl && matches!(self.cmd, 0x03 | 0x0b) {
            self.end(now_ns);
        }
    }

    /// Strict like silicon, for the IC-9700's S25FL127S only (where the
    /// evidence is; the IC-7300's and IC-705's parts keep the lenient
    /// model): a manual-mode frame reaches the part only with CMNCR as
    /// Icom's working drivers set it, the data-phase bit set and IO3
    /// (HOLD#/RESET#) not driven low. On 2 December a real IC-9700 running
    /// the companion firmware project's prologue, which entered manual mode with the XIP
    /// value plus MD (0x817F7300, bit 5 clear), read SR1 00 and CR1 00 and
    /// never saw WEL, while Icom's 0x81FFF320 works. The rule is the
    /// observable difference; which of bit 5 and IO3's level the silicon
    /// objects to is not established offline (both are checked).
    /// DRCR.SSLE and SSLN, strict like silicon for the IC-9700's part (the
    /// evidence; the IC-7300's and IC-705's keep "idle at once"). hv does
    /// not see the CPU's reads from the XIP window, so it takes the window
    /// as read when external-address mode with SSLE is enabled: SPBSSL
    /// stays asserted (CMNSR.SSLF = 1) until DRCR.SSLN is written. On
    /// silicon the extension also ends on a non-contiguous access or a
    /// timeout; neither is modelled (assumed: the CPU keeps reading).
    /// SSLN reads back 0. On 2 December the companion firmware project's prologue, polling
    /// CMNSR for TEND && !SSLF before writing SSLN with DRCR 0x010F0301
    /// (SSLE set), gave up at entry on a real IC-9700; Icom's entry writes
    /// RCF and SSLN first, then DRCR = 0, and polls nothing.
    /// A later cache flush is not a new XIP access: E1.50 2005b9ac
    /// explicitly releases SSLN, flushes RCF separately, disables DRCR,
    /// then enters manual mode. Do not reassert SSL on that RCF write.
    fn ssl_extension(&mut self, was_reading: bool) {
        if self.part.jedec != FlashPart::S25FL127S.jedec { return; }
        let drcr = self.regs.get(DRCR, 4);
        if drcr & DRCR_RCF != 0 {
            self.regs.set(DRCR, 4, drcr & !DRCR_RCF);
        }
        let drcr = drcr & !DRCR_RCF;
        if drcr & DRCR_SSLN != 0 {
            self.ssl_extended = false;
            self.regs.set(DRCR, 4, drcr & !DRCR_SSLN);
        } else if !was_reading && drcr & DRCR_SSLE != 0 && self.regs.get(CMNCR, 4) & CMNCR_MD == 0 {
            self.ssl_extended = true;
        }
    }

    fn manual_mode_ok(&self) -> bool {
        if self.part.jedec != FlashPart::S25FL127S.jedec { return true; }
        let c = self.regs.get(CMNCR, 4);
        c & CMNCR_DATA_PHASE != 0 && c & CMNCR_IO3FV != 0 && c & CMNCR_MOIIO3 != 0
    }

    fn transfer(&mut self, now: u64, smcr: u32) {
        let enr = self.regs.get(SMENR, 4);
        if !self.ssl && !self.manual_mode_ok() {
            // The part sees no valid command: nothing happens, reads 0.
            self.ssl = true;
            self.cmd = 0;
            self.ignored = true;
            self.garbled = true;
            self.log.garbled += 1;
        } else if enr & SMENR_CDE != 0 && !self.ssl {
            let ade = (enr >> 8) & 0xf;
            self.ssl = true;
            self.begin(now, (self.regs.get(SMCMR, 4) >> 16) as u8, self.regs.get(SMADR, 4), ade == 0x7 || ade == 0xf);
        } else if enr & SMENR_OCDE != 0 && !self.ssl {
            // The optional command alone (SMCMR[7:0]): no address.
            self.ssl = true;
            self.begin(now, self.regs.get(SMCMR, 4) as u8, 0, false);
        } else if !self.ssl {
            // Data with no command open: talks to nothing.
            self.ssl = true;
            self.cmd = 0;
            self.ignored = false;
        }
        let n = match enr & 0xf {
            0x8 => 1,
            0xc => 2,
            0xf => 4,
            _ => 0,
        };
        if n > 0 && smcr & SMCR_SPIWE != 0 {
            let w = self.regs.get(SMWDR0, 4);
            for i in 0..n {
                self.data_out(now, (w >> (8 * i)) as u8);
            }
        }
        if n > 0 && smcr & SMCR_SPIRE != 0 {
            let mut r = 0u32;
            for i in 0..n {
                r |= (self.data_in(now) as u32) << (8 * i);
            }
            self.rdr0 = r;
        }
        if smcr & SMCR_SSLKP == 0 {
            self.end(now);
        }
    }
}

impl Default for Spibsc {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Spibsc {
    fn name(&self) -> &'static str {
        "spibsc"
    }

    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        if offset == CMNSR {
            // A real IC-9700 in XIP with SSLE (2 Dec, under the companion firmware project):
            // CMNSR 0x2, SSLF set and TEND clear while SSL is held.
            return if self.ssl_extended { CMNSR_SSLF } else { CMNSR_TEND };
        }
        let mask = if size >= 4 { u32::MAX } else { (1 << (8 * size as u32)) - 1 };
        // SMRDR0 holds what the last read transfer clocked in; SMRDR1 has
        // no command here that fills it.
        if offset & !3 == SMRDR0 {
            return self.rdr0 >> (8 * (offset & 3)) & mask;
        }
        if offset & !3 == SMRDR1 {
            return mask;
        }
        self.regs.get(offset, size)
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        if offset == CMNSR {
            return;
        }
        let was_reading = self.regs.get(DRCR, 4) & DRCR_SSLE != 0
            && self.regs.get(CMNCR, 4) & CMNCR_MD == 0;
        self.regs.set(offset, size, value);
        if offset & !3 == DRCR || offset & !3 == CMNCR {
            self.ssl_extension(was_reading);
        }
        if offset & !3 == SMCR {
            // SPIE starts a transfer and reads 0.
            let smcr = self.regs.get(SMCR, 4);
            if smcr & SMCR_SPIE != 0 {
                self.regs.set(SMCR, 4, smcr & !SMCR_SPIE);
                self.transfer(ctx.now_ns, smcr);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn main_controller_reset_does_not_power_cycle_the_flash() {
        let mut s = Spibsc::with_part(FlashPart::S25FL127S);
        s.sr = SR_WEL | SR_WIP;
        s.cr1 = CR1_FREEZE;
        s.busy_until = 123_000_000;
        s.ssl = true;
        s.ssl_extended = true;
        s.reset_controller();
        assert_eq!(s.sr, SR_WEL | SR_WIP);
        assert_eq!(s.cr1, CR1_FREEZE);
        assert_eq!(s.busy_until, 123_000_000);
        assert!(!s.ssl && !s.ssl_extended);
    }

    extern crate std;
    use std::boxed::Box;
    use std::vec;

    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn ready_and_storage() {
        let mut s = Spibsc::new();
        assert_eq!(s.read(&T, CMNSR, 4) & CMNSR_TEND, 1);
        s.write(&T, CMNSR, 4, 0);
        assert_eq!(s.read(&T, CMNSR, 4), 1, "status is not storage");
        s.write(&T, 0x00, 4, 0x017f_7300);
        assert_eq!(s.read(&T, 0x00, 4), 0x017f_7300);
        assert_eq!(s.read(&T, SMRDR0, 4), 0xffff_ffff, "SPI-mode reads: all ones");
        assert_eq!(s.read(&T, SMRDR1, 1), 0xff);
    }

    /// A flash driver's sequence, as the firmware's makes it.
    struct Drv {
        s: Spibsc,
        now: u64,
    }

    const ADE24: u32 = 0x7 << 8;
    /// The IC-9700's own manual-mode CMNCR (bootstrap and updater).
    const ICOM_MANUAL: u32 = 0x81ff_f320;

    #[test]
    fn audit_counts_rejected_commands_and_survives_reset() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        d.s.audit_writes();
        for (op, addr) in [(3, Some(0)), (0x0b, Some(0)), (5, None), (0x9f, None)] {
            d.xfer(Some((op, addr)), 8, None, false);
        }
        assert!(d.s.write_audit().unwrap().is_read_only());
        // PP, SE and WRR are rejected without WEL; all must still count.
        for (op, addr) in [(2, Some(0)), (0xd8, Some(0)), (1, None), (6, None), (0x30, None)] {
            d.xfer(Some((op, addr)), 0, None, false);
        }
        let a = d.s.write_audit().unwrap();
        assert_eq!((a.wren, a.program, a.erase, a.register_write, a.other), (1, 1, 1, 1, 1));
        d.s.reset();
        assert_eq!(d.s.write_audit(), Some(a));
        assert_eq!(d.s.flash().unwrap(), vec![0xff; 1 << 24]);
    }

    impl Drv {
        fn new(size: usize, part: FlashPart) -> Drv {
            let mut s = Spibsc::new();
            s.write(&T, CMNCR, 4, ICOM_MANUAL);
            s.attach(Box::leak(vec![0xffu8; size].into_boxed_slice()), part, no_clean);
            Drv { s, now: 0 }
        }
        fn ctx(&self) -> Ctx {
            Ctx { now_ns: self.now }
        }
        /// One transfer: opcode (and address) if `cmd`, `data` bytes out
        /// or in, SSL kept if `keep`. Returns SMRDR0.
        fn xfer(&mut self, cmd: Option<(u8, Option<u32>)>, bits: u32, out: Option<u32>, keep: bool) -> u32 {
            let c = self.ctx();
            let mut enr = match bits {
                8 => 0x8,
                16 => 0xc,
                32 => 0xf,
                _ => 0,
            };
            if let Some((op, addr)) = cmd {
                enr |= SMENR_CDE;
                self.s.write(&c, SMCMR, 4, (op as u32) << 16);
                if let Some(a) = addr {
                    enr |= ADE24;
                    self.s.write(&c, SMADR, 4, a);
                }
            }
            self.s.write(&c, SMENR, 4, enr);
            let mut smcr = SMCR_SPIE;
            if let Some(w) = out {
                self.s.write(&c, SMWDR0, 4, w);
                smcr |= SMCR_SPIWE;
            } else if bits > 0 {
                smcr |= SMCR_SPIRE;
            }
            if keep {
                smcr |= SMCR_SSLKP;
            }
            self.s.write(&c, SMCR, 4, smcr);
            self.s.read(&c, SMRDR0, 4)
        }
        fn rdsr(&mut self) -> u8 {
            self.xfer(Some((0x05, None)), 8, None, false) as u8
        }
        fn wren(&mut self) {
            self.xfer(Some((0x06, None)), 0, None, false);
        }
        fn wrsr(&mut self, sr: u8) {
            self.wren();
            self.xfer(Some((0x01, None)), 8, Some(sr as u32), false);
        }
        fn clsr(&mut self) {
            self.xfer(Some((0x30, None)), 0, None, false);
        }
        fn wait(&mut self) -> u64 {
            let t0 = self.now;
            while self.rdsr() & SR_WIP != 0 {
                self.now += 10_000;
            }
            self.now - t0
        }
        fn flash(&self) -> &[u8] {
            self.s.flash().unwrap()
        }
    }

    #[test]
    fn protected_program_error_requires_clsr_then_wrsr_zero_unlocks() {
        let mut d = Drv::new(1 << 24, FlashPart { bp_power_up: 7, ..FlashPart::S25FL127S });
        d.xfer(Some((0x02, Some(0x1234))), 8, Some(0), false);
        d.xfer(Some((0xd8, Some(0))), 0, None, false);
        assert_eq!(d.rdsr(), SR_BP, "without WREN, protection is not evaluated");
        d.wren();
        d.xfer(Some((0x02, Some(0x1234))), 32, Some(0x1234_5678), true);
        d.xfer(None, 32, Some(0), false);
        assert!(d.flash().iter().all(|&b| b == 0xff));
        assert_eq!(d.rdsr(), SR_BP | SR_P_ERR | SR_WIP | SR_WEL);
        d.now += 60_000_000_000;
        // Time and WRR cannot clear the latched error or its busy state.
        d.wrsr(0);
        assert_eq!(d.rdsr(), SR_BP | SR_P_ERR | SR_WIP | SR_WEL);
        assert_eq!((d.s.log.page_programs, d.s.log.bytes_programmed, d.s.log.wrsr), (0, 0, 0));
        d.clsr();
        assert_eq!(d.rdsr(), SR_BP | SR_WEL, "CLSR clears WIP/error, keeps WEL");
        d.xfer(Some((0x04, None)), 0, None, false);
        assert_eq!(d.rdsr(), SR_BP);
        d.wrsr(0);
        assert_eq!(d.rdsr(), 0);
        d.wren();
        d.xfer(Some((0x02, Some(0x1234))), 32, Some(0x1234_5678), false);
        assert_eq!(&d.flash()[0x1234..0x1238], &0x1234_5678u32.to_le_bytes());
        assert_eq!(d.rdsr(), SR_WEL | SR_WIP);
        d.wait();
        assert_eq!(d.rdsr(), 0);
        // The error flags are read-only, even if WRR tries to set them.
        d.wrsr(SR_P_ERR | SR_E_ERR);
        assert_eq!(d.rdsr(), 0);
        d.clsr(); // no WREN needed
        assert_eq!(d.rdsr(), 0);
    }

    #[test]
    fn every_bp_code_and_tbprot_boundary_blocks_program_and_sector_erase() {
        const SIZE: u32 = 16 << 20;
        // Rev. *K tables 34/35, in KiB (independent expected ranges).
        const KB: [u32; 8] = [0, 256, 512, 1024, 2048, 4096, 8192, 16384];
        let mut d = Drv::new(SIZE as usize, FlashPart::S25FL127S);
        for bottom in [false, true] {
            d.s.set_cr1(CR1_FIELDED | if bottom { CR1_TBPROT } else { 0 });
            for (bp, kb) in KB.into_iter().enumerate() {
                d.wrsr((bp as u8) << 2);
                let edge = if bottom { kb * 1024 } else { SIZE - kb * 1024 };
                for addr in [0, edge.saturating_sub(1), edge.min(SIZE - 1), SIZE - 1] {
                    let protected = kb != 0 && if bottom { addr < edge } else { addr >= edge };
                    let page = (addr & !255) as usize;
                    d.s.flash.as_deref_mut().unwrap()[page..page + PAGE].fill(0xff);
                    d.wren();
                    // Cross the page end: protection covers the wrapped bytes too.
                    d.xfer(Some((0x02, Some(addr))), 32, Some(0), false);
                    if protected {
                        assert_eq!(d.rdsr() & (SR_P_ERR | SR_E_ERR | SR_WIP | SR_WEL), SR_P_ERR | SR_WIP | SR_WEL);
                        assert!(d.flash()[page..page + PAGE].iter().all(|&b| b == 0xff), "bp={bp} bottom={bottom} addr={addr:x}");
                        d.clsr();
                    } else {
                        assert_eq!(d.flash()[addr as usize], 0);
                        d.wait();
                        assert_eq!(d.rdsr() & (SR_P_ERR | SR_E_ERR | SR_WIP | SR_WEL), 0);
                    }
                    for (op, len, ns) in [(0x20, 0x1000, d.s.part.erase_4k_ns), (0xd8, 0x10000, d.s.part.erase_64k_ns)] {
                        let start = (addr & !(len - 1)) as usize;
                        let end = start + len as usize;
                        d.s.flash.as_deref_mut().unwrap()[start..end].fill(0);
                        let erases = d.s.log.erases;
                        d.wren();
                        d.xfer(Some((op, Some(addr))), 0, None, false);
                        if protected {
                            assert_eq!(d.rdsr() & (SR_P_ERR | SR_E_ERR | SR_WIP | SR_WEL), SR_E_ERR | SR_WIP | SR_WEL);
                            assert!(d.flash()[start..end].iter().all(|&b| b == 0));
                            assert_eq!(d.s.log.erases, erases);
                            d.now += ns * 2;
                            assert_ne!(d.rdsr() & SR_WIP, 0, "error does not time out");
                            d.clsr();
                        } else {
                            assert!(d.flash()[start..end].iter().all(|&b| b == 0xff));
                            d.now += ns;
                            assert_eq!(d.rdsr() & (SR_P_ERR | SR_E_ERR | SR_WIP | SR_WEL), 0);
                            assert_eq!(d.s.log.erases, erases + 1);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn protected_bulk_erase_is_ignored_without_error() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        d.s.flash.as_deref_mut().unwrap().fill(0);
        for bp in 1..=7 {
            d.wrsr(bp << 2);
            for opcode in [0xc7, 0x60] {
                d.wren();
                d.xfer(Some((opcode, None)), 0, None, false);
                assert_eq!(d.rdsr(), (bp << 2) | SR_WEL);
                assert_eq!(d.s.log.erases, 0);
            }
        }
        assert!(d.flash().iter().all(|&b| b == 0));
        d.wrsr(0);
        d.wren();
        d.xfer(Some((0xc7, None)), 0, None, false);
        assert_eq!(d.rdsr(), SR_WIP | SR_WEL);
        assert!(d.flash().iter().all(|&b| b == 0xff));
        d.now += d.s.part.chip_erase_ns;
        assert_eq!(d.rdsr(), 0);
    }

    #[test]
    fn bpnv_resets_to_all_protected_and_nv_bp_survives_resets() {
        let mut d = Drv::new(1 << 24, FlashPart { bpnv: true, bp_power_up: 1, ..FlashPart::S25FL127S });
        assert_eq!(d.rdsr(), SR_BP, "BPNV overrides initial BP");
        assert_eq!(d.xfer(Some((0x35, None)), 8, None, false), (CR1_FIELDED | CR1_BPNV) as u32);
        d.wrsr(0);
        d.wren();
        d.xfer(Some((0xf0, None)), 0, None, false);
        assert_eq!(d.rdsr(), SR_BP, "software reset clears WEL and restores BP");
        d.wrsr(0);
        d.s.reset();
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(d.rdsr(), SR_BP, "chip reset restores BP");
        d.wren();
        d.xfer(Some((0x02, Some(0))), 8, Some(0), false);
        assert_eq!(d.rdsr(), SR_BP | SR_P_ERR | SR_WIP | SR_WEL);
        assert_eq!(d.flash()[0], 0xff);
        d.xfer(Some((0xf0, None)), 0, None, false);
        assert_eq!(d.rdsr(), SR_BP, "RESET is accepted in the latched error state");
        // Changing the OTP mode through WRR, rather than initial defaults,
        // must also survive hv's in-place chip reset.
        let mut nv = Drv::new(1 << 24, FlashPart { bp_power_up: 3, ..FlashPart::S25FL127S });
        assert_eq!(nv.rdsr(), 3 << 2);
        nv.wrsr(SR_SRWD | (5 << 2));
        nv.s.reset();
        nv.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(nv.rdsr(), SR_SRWD | (5 << 2));
        nv.wren();
        nv.xfer(Some((0x01, None)), 16, Some(((CR1_FIELDED | CR1_BPNV) as u32) << 8), false);
        nv.s.reset();
        nv.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(nv.rdsr(), SR_BP);
        nv.wren();
        nv.xfer(Some((0x01, None)), 16, Some((CR1_FIELDED as u32) << 8), false);
        assert_eq!(nv.rdsr(), SR_BP | SR_P_ERR | SR_WIP | SR_WEL, "BPNV cannot be cleared");
        nv.clsr();
        assert_eq!(nv.xfer(Some((0x35, None)), 8, None, false) as u8 & CR1_BPNV, CR1_BPNV);
    }

    #[test]
    fn srwd_wp_and_quad_control_register_writes() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        d.s.set_cr1(0); // WP# rather than IO2
        d.s.set_wp_high(false);
        d.wrsr(SR_SRWD | SR_BP); // SRWD was zero, so this succeeds
        d.wren();
        d.xfer(Some((0x01, None)), 16, Some((CR1_FIELDED as u32) << 8), false);
        assert_eq!(d.rdsr(), SR_SRWD | SR_BP | SR_WEL, "WP# + old SRWD rejects whole WRR");
        assert_eq!(d.xfer(Some((0x35, None)), 8, None, false), 0);
        d.s.set_wp_high(true);
        d.wrsr(0);
        assert_eq!(d.rdsr(), 0, "high WP# permits clearing SRWD/BP");
        // QUAD disables hardware protection even with WP# low and SRWD set.
        d.s.set_cr1(CR1_FIELDED);
        d.wrsr(SR_SRWD | SR_BP);
        d.s.set_wp_high(false);
        d.wrsr(0);
        assert_eq!(d.rdsr(), 0);
        // WP# alone does not protect the memory array or disable WRR.
        d.s.set_cr1(0);
        d.wrsr(1 << 2);
        d.wren();
        d.xfer(Some((0x02, Some(0))), 8, Some(0), false);
        d.wait();
        assert_eq!(d.flash()[0], 0);
    }

    #[test]
    fn freeze_keeps_bp_until_hardware_reset() {
        let mut d = Drv::new(1 << 24, FlashPart { bpnv: true, ..FlashPart::S25FL127S });
        d.wren();
        d.xfer(Some((0x01, None)), 16, Some(((CR1_FIELDED | CR1_BPNV | CR1_FREEZE) as u32) << 8 | (1 << 2)), false);
        d.wrsr(0);
        assert_eq!(d.rdsr(), 1 << 2);
        d.xfer(Some((0xf0, None)), 0, None, false);
        assert_eq!(d.rdsr(), 1 << 2, "software reset cannot bypass FREEZE");
        d.s.reset();
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(d.rdsr(), SR_BP);
        d.wrsr(0);
        assert_eq!(d.rdsr(), 0);
    }

    #[test]
    fn e150_sd_update_single_wrsr_zero_works_with_bpnv() {
        // Direct SPIBSC driver replay of the observed E1.50 SD-updater
        // protocol (notes/fwtry.md). All payloads here are synthetic.
        let mut d = Drv::new(1 << 24, FlashPart { bpnv: true, ..FlashPart::S25FL127S });
        assert_eq!(d.rdsr(), SR_BP);
        d.wrsr(0); // exactly one one-byte WRR; it must leave CR1/BPNV alone
        // Bootstrap, inactive slot and marker: exercise both protected ends
        // as well as slot B, using one representative page in each sector.
        for addr in [0, 0x800000, 0xa90000, 0xff0000] {
            d.wren();
            d.xfer(Some((0xd8, Some(addr))), 0, None, false);
            d.now += d.s.part.erase_64k_ns;
            assert_eq!(d.rdsr(), 0);
            d.wren();
            d.xfer(Some((0x02, Some(addr))), 0, None, true);
            for n in 0..64 {
                d.xfer(None, 32, Some(0xa55a_3cc3), n != 63);
            }
            d.wait();
            assert_eq!(d.rdsr(), 0);
            for word in d.flash()[addr as usize..addr as usize + PAGE].chunks_exact(4) {
                assert_eq!(word, &0xa55a_3cc3u32.to_le_bytes());
            }
        }
        assert_eq!((d.s.log.wrsr, d.s.log.wrsr_last), (1, 0));
        assert_eq!((d.s.log.erases, d.s.log.page_programs, d.s.log.bytes_programmed), (4, 4, 1024));
        d.s.reset();
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(d.rdsr(), SR_BP, "updater's restart restores protection");
        assert_eq!(&d.flash()[0xff0000..0xff0004], &0xa55a_3cc3u32.to_le_bytes());
    }

    #[test]
    fn ic7300_status_storage_and_programming_remain_unchanged() {
        let mut d = Drv::new(1 << 23, FlashPart::EN25Q64);
        d.wrsr(0xfc); // Eon QE/status bits retain their old storage semantics.
        assert_eq!(d.rdsr(), 0xfc);
        d.wren();
        d.xfer(Some((0x02, Some(0x100))), 8, Some(0x5a), false);
        d.wait();
        assert_eq!(d.flash()[0x100], 0x5a);
        d.clsr(); // not an Eon command in this model
        assert_eq!(d.rdsr(), 0xfc);
        d.wren();
        d.xfer(Some((0x20, Some(0x100))), 0, None, false);
        d.now += d.s.part.erase_4k_ns;
        assert_eq!(d.rdsr(), 0xfc);
        assert_eq!(d.flash()[0x100], 0xff);
    }

    #[test]
    fn cr1_reads_quad_set_and_takes_wrr_s_second_byte() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        let rdcr = |d: &mut Drv| d.xfer(Some((0x35, None)), 8, None, false) as u8;
        assert_eq!(rdcr(&mut d), CR1_FIELDED, "as in a fielded radio: QUAD set");
        d.s.set_cr1(CR1_FACTORY);
        assert_eq!(rdcr(&mut d), 0x00, "a blank part");
        // WRR: status then configuration, the bootstrap's way of setting QUAD.
        d.wren();
        d.xfer(Some((0x01, None)), 16, Some(0x0200), false);
        assert_eq!(rdcr(&mut d), 0x02, "QUAD set");
        // One-time bits only ever set; QUAD clears again.
        d.wren();
        d.xfer(Some((0x01, None)), 16, Some(0x2400), false);
        d.wren();
        d.xfer(Some((0x01, None)), 16, Some(0x0000), false);
        assert_ne!(d.rdsr() & SR_P_ERR, 0, "clearing OTP fails");
        d.clsr();
        assert_eq!(rdcr(&mut d), 0x24, "TBPROT and TBPARM stay; QUAD rewritable");
        // Without WREN nothing changes; a one-byte WRR leaves CR1 alone.
        d.xfer(Some((0x04, None)), 0, None, false);
        d.xfer(Some((0x01, None)), 16, Some(0x0200), false);
        d.wren();
        d.xfer(Some((0x01, None)), 8, Some(0x00), false);
        assert_eq!(rdcr(&mut d), 0x24);
    }

    #[test]
    fn parts_without_cr1_read_35h_as_all_ones() {
        let mut d = Drv::new(1 << 23, FlashPart::EN25Q64);
        assert_eq!(d.xfer(Some((0x35, None)), 8, None, false) as u8, 0xff);
    }

    #[test]
    fn a_manual_mode_with_the_xip_cmncr_reaches_no_command() {
        // The companion firmware project's build fb24a6c entry: the XIP value plus MD.
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        d.s.write(&T, CMNCR, 4, 0x817f_7300);
        assert_eq!(d.xfer(Some((0x05, None)), 8, None, false) as u8, 0x00, "RDSR reads 0");
        assert_eq!(d.xfer(Some((0x35, None)), 8, None, false) as u8, 0x00, "RDCR reads 0");
        d.wren();
        assert_eq!(d.s.status_at(0) & SR_WEL, 0, "WREN never reached the part");
        d.xfer(Some((0x02, Some(0x10_0000))), 8, Some(0x00), false);
        assert_eq!(d.flash()[0x10_0000], 0xff, "nothing programmed");
        assert!(d.s.log.garbled >= 4);
        // Icom's own manual-mode setting: all works.
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert_eq!(d.xfer(Some((0x35, None)), 8, None, false) as u8, CR1_FIELDED);
        d.wren();
        assert_eq!(d.rdsr() & SR_WEL, SR_WEL);
        // IO3 driven low (HOLD#/RESET# asserted) is refused too.
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL & !(3 << 14));
        assert_eq!(d.rdsr(), 0);
    }

    #[test]
    fn xip_with_ssle_holds_ssl_until_ssln() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        let idle = |d: &mut Drv| d.s.read(&T, CMNSR, 4) == CMNSR_TEND;
        // The bootstrap's XIP set-up: CMNCR MD = 0, DRCR 0x000F0301.
        d.s.write(&T, CMNCR, 4, 0x017f_7300);
        d.s.write(&T, DRCR, 4, 0x000f_0301);
        assert_eq!(d.s.read(&T, CMNSR, 4), CMNSR_SSLF, "as a real IC-9700 reads it in XIP: 0x2");
        assert_eq!(d.s.read(&T, DRCR, 4), 0x000f_0101, "RCF reads 0, as on the radio");
        // The companion firmware project's build fb24a6c polls here before SSLN: not idle.
        d.s.write(&T, DRCR, 4, 0x010f_0301);
        assert!(idle(&mut d), "SSLN negated it");
        assert_eq!(d.s.read(&T, DRCR, 4), 0x000f_0101, "SSLN and RCF read 0");
        // E1.50 2005b9ac flushes RCF separately after releasing SSLN.
        // A cache flush is not another external read and must not undo
        // that explicit release while SSLE remains enabled.
        d.s.write(&T, DRCR, 4, 0x000f_0301);
        assert!(idle(&mut d), "RCF after SSLN does not reassert SSL");
        // Icom's sf0_enter_spi_mode: then DRCR = 0, then MD = 1:
        // and back to XIP with SSLE re-arms it.
        d.s.write(&T, DRCR, 4, 0);
        d.s.write(&T, CMNCR, 4, ICOM_MANUAL);
        assert!(idle(&mut d));
        d.s.write(&T, DRCR, 4, 0x000f_0301);
        d.s.write(&T, CMNCR, 4, 0x017f_7300);
        assert!(!idle(&mut d));
    }

    #[test]
    fn external_ssln_does_not_end_a_manual_read_frame() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        d.s.write(&T, CMNCR, 4, 0x81ff_f368);
        d.xfer(Some((3, Some(0x100000))), 0, None, true);
        d.s.write(&T, DRCR, 4, DRCR_SSLN);
        // R01UH0403 Rev7 17.5.12: manual SSLKP retention ends with a
        // subsequent transfer with SSLKP clear, not external-mode SSLN.
        assert!(d.s.ssl);
        d.xfer(None, 32, None, false);
        assert!(!d.s.ssl);
        d.wren();
        assert_eq!(d.rdsr() & SR_WEL, SR_WEL);
    }

    #[test]
    fn other_parts_keep_the_lenient_manual_mode() {
        let mut d = Drv::new(1 << 23, FlashPart::EN25Q64);
        d.s.write(&T, CMNCR, 4, 1 << 31);
        d.wren();
        assert_eq!(d.rdsr() & SR_WEL, SR_WEL);
    }

    #[test]
    fn rdid_answers_the_part() {
        let mut d = Drv::new(1 << 24, FlashPart::S25FL127S);
        let v = d.xfer(Some((0x9f, None)), 8, None, true);
        let v2 = d.xfer(None, 16, None, false);
        assert_eq!((v & 0xff, v2 & 0xffff), (0x01, 0x1820));
    }

    #[test]
    fn erase_and_program_need_wel_and_take_time() {
        let mut d = Drv::new(1 << 23, FlashPart::EN25Q64);
        d.s.flash.as_deref_mut().unwrap()[0x1_0000..0x2_0000].fill(0x00);
        // No WEL: refused, nothing changes.
        d.xfer(Some((0xd8, Some(0x1_2345))), 0, None, false);
        assert_eq!(d.flash()[0x1_0000], 0x00);
        assert_eq!(d.s.log.refused_wel, 1);
        d.wren();
        assert_eq!(d.rdsr() & SR_WEL, SR_WEL);
        d.xfer(Some((0xd8, Some(0x1_2345))), 0, None, false);
        assert!(d.flash()[0x1_0000..0x2_0000].iter().all(|&b| b == 0xff), "the whole 64K block");
        assert_eq!(d.rdsr() & (SR_WIP | SR_WEL), SR_WIP | SR_WEL, "busy, WEL held until the end");
        // Busy: a WREN and a program are ignored.
        d.wren();
        d.xfer(Some((0x02, Some(0x1_0000))), 8, Some(0x12), false);
        assert_eq!(d.flash()[0x1_0000], 0xff);
        assert!(d.s.log.refused_busy >= 2);
        let waited = d.wait();
        assert!((290_000_000..=310_000_000).contains(&waited), "64K erase ~300 ms, waited {waited}");
        assert_eq!(d.rdsr() & SR_WEL, 0, "WEL cleared when the erase ended");
        // A page program, in 32-bit words with SSL held, wrapping in its page.
        d.wren();
        d.xfer(Some((0x02, Some(0x1_00fe))), 32, Some(0x4433_2211), true);
        d.xfer(None, 8, Some(0x55), false);
        let f = d.flash();
        assert_eq!((f[0x1_00fe], f[0x1_00ff], f[0x1_0000], f[0x1_0001], f[0x1_0002]), (0x11, 0x22, 0x33, 0x44, 0x55));
        assert_eq!(d.rdsr() & SR_WIP, SR_WIP);
        d.wait();
        // Programming ANDs: it cannot set bits.
        d.wren();
        d.xfer(Some((0x02, Some(0x1_0000))), 8, Some(0xff), false);
        d.wait();
        assert_eq!(d.flash()[0x1_0000], 0x33);
        assert_eq!((d.s.log.erases, d.s.log.page_programs, d.s.log.erase_at[0].0), (1, 2, 0x1_0000));
        assert_eq!(d.s.log.programmed[0], 1 << 1);
        // And a read back through SPI mode.
        let v = d.xfer(Some((0x03, Some(0x1_00fe))), 32, None, false);
        assert_eq!(v, 0xffff_2211, "a read runs on past the page, unlike a program");
    }

    #[test]
    fn a_4k_erase_and_a_status_write() {
        let mut d = Drv::new(1 << 24, FlashPart::IS25LP128);
        d.s.flash.as_deref_mut().unwrap()[..0x2000].fill(0);
        d.wren();
        d.xfer(Some((0x20, Some(0x1fff))), 0, None, false);
        assert!(d.flash()[0x1000..0x2000].iter().all(|&b| b == 0xff));
        assert_eq!(d.flash()[0xfff], 0);
        d.wait();
        d.wren();
        d.xfer(Some((0x01, None)), 8, Some(0x42), false);
        d.wait();
        assert_eq!((d.s.log.wrsr, d.s.log.wrsr_last), (1, 0x42));
        assert_eq!(d.rdsr() & SR_STORED, 0x42 & SR_STORED);
    }

    /// The IC-705 loader's quad-enable sequence (0x200042c0-0x20004420).
    #[test]
    fn the_status_register_takes_wren_and_wrsr() {
        let mut s = Spibsc::new();
        let rdsr = |s: &mut Spibsc| {
            s.write(&T, SMCMR, 4, 0x05 << 16);
            s.write(&T, SMENR, 4, SMENR_CDE);
            s.write(&T, SMCR, 4, SMCR_SSLKP | SMCR_SPIE);
            s.write(&T, SMENR, 4, 0x8);
            s.write(&T, SMCR, 4, SMCR_SPIRE | SMCR_SPIE);
            s.read(&T, SMRDR0, 4) as u8
        };
        assert_eq!(rdsr(&mut s), 0, "quad enable clear");
        s.write(&T, SMCMR, 4, 0x06 << 16);
        s.write(&T, SMENR, 4, SMENR_CDE);
        s.write(&T, SMCR, 4, SMCR_SPIE);
        assert_eq!(rdsr(&mut s) & SR_WEL, SR_WEL, "WREN sets WEL");
        s.write(&T, SMCMR, 4, 0x01 << 16);
        s.write(&T, SMWDR0, 1, 0x40);
        s.write(&T, SMENR, 4, SMENR_CDE | 0x8);
        s.write(&T, SMCR, 4, SMCR_SPIWE | SMCR_SPIE);
        assert_eq!(rdsr(&mut s), 0x40, "QE written, WEL and WIP clear");
        assert_eq!(s.read(&T, SMCR, 4) & SMCR_SPIE, 0, "SPIE reads 0");
        // Without WREN a WRSR is ignored.
        s.write(&T, SMWDR0, 1, 0x00);
        s.write(&T, SMCR, 4, SMCR_SPIWE | SMCR_SPIE);
        s.write(&T, SMENR, 4, SMENR_CDE | 0x8);
        s.write(&T, SMCMR, 4, 0x01 << 16);
        s.write(&T, SMCR, 4, SMCR_SPIWE | SMCR_SPIE);
        assert_eq!(rdsr(&mut s), 0x40);
        // RDID answers the radio's part.
        s.set_flash_id([0x9d, 0x60, 0x18]);
        s.write(&T, SMCMR, 4, 0x9f << 16);
        s.write(&T, SMENR, 4, SMENR_CDE | 0x8);
        s.write(&T, SMCR, 4, SMCR_SSLKP | SMCR_SPIRE | SMCR_SPIE);
        assert_eq!(s.read(&T, SMRDR0, 4), 0x9d);
    }
}
