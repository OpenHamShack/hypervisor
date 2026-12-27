//! EMMC2: the BCM2711's SD card controller, and the card behind it, far
//! enough to read sectors - stage (c) of `build/q/pi400-bringup.md`.
//!
//! On the Zero the card is on SDHOST (`kernel/src/sd.rs`), a Broadcom
//! block of its own. The BCM2711 keeps SDHOST but wires the Pi 4 family's
//! slot to EMMC2 instead, a second Arasan-style controller beside the
//! old EMMC (which on the Pi 400, as on the Zero, belongs to the Wi-Fi).
//! The BCM2711 datasheet names EMMC2 only in its interrupt table (VC IRQ
//! 62, "EMMC & EMMC2") and documents neither its address nor its
//! registers. So:
//!
//! - **Registers**: the SD Association's SD Host Controller Simplified
//!   Specification (version 3.00 register map). The kernel's EMMC driver
//!   (`kernel/src/sdhci.rs`) programs the same map from the BCM2835
//!   datasheet, whose chapter 5 is that standard set, and has read and
//!   written the card through it on the board. As there, every access is
//!   a 32-bit word - the BCM2835's EMMC ignores narrower ones, and
//!   assuming EMMC2 shares the quirk costs nothing if it doesn't.
//! - **Card protocol**: the SD Physical Layer Simplified Specification
//!   (identification, 4.2; commands, 4.7; CSD, 5.3).
//! - **Address**: [`EMMC2`] is the one number here no permitted document
//!   gives. It is QEMU 11's `raspi4b` memory map (`info mtree`, the
//!   emulator's monitor output, not its source) - which places a second
//!   SDHCI at legacy 0x7E34_0000 beside EMMC at 0x7E30_0000 - and the
//!   first boot on the board is what confirms it (docs/pi400.md, stage (c):
//!   "emmc2: version" reads the controller's own version register, which
//!   nothing else at that address would answer with).
//! - **Clock**: the firmware's EMMC2 clock (wiki clock id 0xC), passed in
//!   by the caller; if it gives none, the controller's own capabilities
//!   register (base clock field), and failing that 100 MHz, the figure the
//!   wiki's own example quotes for EMMC ("50/100MHz").
//!
//! Writes (CMD24 and CMD25, Physical Layer 4.3.3-4.3.4) came after stage
//! (c), for zboot to install a program to its own card (`bsp/pi400/zboot`,
//! docs/pi400.md "Installing to the card"). A write is only reported done
//! once the card itself says so: the host's transfer-complete means the
//! last block went out and the card released busy, but not that the card
//! accepted it, so every write ends with CMD13 until the card is back in
//! the transfer state with no error bit set (4.10.1, "card status"). The
//! card's write cache (an SD 6.0 extension, off unless the host enables
//! it with CMD48/49) is never turned on, so a card back in `tran` holds
//! the data, and `flush` has nothing more to do.
//!
//! Deliberately not done: no DMA (programmed I/O through the buffer port,
//! as the kernel's EMMC driver does), no high speed or UHS modes (default
//! speed, 25 MHz, 3.3 V signalling, 4-bit), no interrupts (polled), no
//! pre-erase (ACMD23) for multi-block writes - a speed hint only. Each is
//! a later change behind this same interface.
//!
//! The board passes volatile MMIO and its counter; the sibling kernel's
//! `tests/emmc2.rs` passes a model of an SDHCI and an SD card built from
//! the two specifications, and reads littlefs and FAT images through this
//! driver.
//!
//! **In icom-hv** (from the sibling kernel at 9a009ee18, unchanged
//! but for `Bus` and the address above): the network core opens the card
//! with it for the control port's `install` and for confirming a trial
//! (host/net cardinstall.rs). The radio's own SD card is a RAM disk on
//! core 0 and never touches EMMC2. zboot has already identified the card
//! by the time hv runs; `identify` starts again from CMD0 regardless,
//! which is what the sibling kernel does after zboot too.

use core::cell::Cell;

/// Register access, as the sibling kernel's `bsp_pi400::bus::Bus`: the board's is
/// a volatile word, a test's a model.
pub trait Bus {
    fn read(&self, addr: usize) -> u32;
    fn write(&self, addr: usize, value: u32);
}

/// ARM address of EMMC2 in low peripheral mode (see the module comment for
/// where the number comes from, and how the board confirms it): legacy
/// 0x7E34_0000, at 0xFE00_0000 + 0x34_0000 here, inside the peripherals'
/// Device mapping (memmap::el2_block).
pub const EMMC2: usize = 0xFE34_0000;
pub const SECTOR: usize = 512;

// Register offsets, SD Host Controller Simplified Specification 2.1.
const ARGUMENT: usize = 0x08;
/// Block size (bits 0-11) and count (16-31).
const BLOCK: usize = 0x04;
/// Transfer mode (0-15) and command (16-31): writing it issues the command.
const COMMAND: usize = 0x0C;
const RESPONSE: usize = 0x10;
const DATA: usize = 0x20;
const PRESENT: usize = 0x24;
/// Host control 1 (0-7), power control (8-15).
const HOST: usize = 0x28;
/// Clock control (0-15), timeout control (16-23), software reset (24-31).
const CLOCK: usize = 0x2C;
/// Normal (0-15) and error (16-31) interrupt status; write 1 to clear.
const STATUS: usize = 0x30;
const STATUS_ENABLE: usize = 0x34;
const SIGNAL_ENABLE: usize = 0x38;
/// Auto CMD error (0-15), host control 2 (16-31).
const HOST2: usize = 0x3C;
const CAPABILITIES: usize = 0x40;
/// Slot interrupt (0-15), host controller version (16-31).
const VERSION: usize = 0xFC;

// Transfer mode and command register.
const TM_BLOCK_COUNT: u32 = 1 << 1;
const TM_AUTO_CMD12: u32 = 1 << 2;
const TM_READ: u32 = 1 << 4;
const TM_MULTI: u32 = 1 << 5;
const CMD_RESP_136: u32 = 1 << 16;
const CMD_RESP_48: u32 = 2 << 16;
const CMD_RESP_48_BUSY: u32 = 3 << 16;
const CMD_CRC: u32 = 1 << 19;
const CMD_INDEX: u32 = 1 << 20;
const CMD_DATA: u32 = 1 << 21;

// Present state.
const INHIBIT_CMD: u32 = 1 << 0;
const INHIBIT_DAT: u32 = 1 << 1;
pub const CARD_INSERTED: u32 = 1 << 16;

// Host control 1 and power control.
const HOST_4BIT: u32 = 1 << 1;
/// SD bus power on, 3.3 V (power control: bit 0 on, bits 1-3 = 111b).
const POWER_3V3: u32 = 0x0F << 8;

// Clock control, timeout and reset.
const CLOCK_INTERNAL: u32 = 1 << 0;
const CLOCK_STABLE: u32 = 1 << 1;
const CLOCK_CARD: u32 = 1 << 2;
const TIMEOUT_MAX: u32 = 0xE << 16;
const RESET_ALL: u32 = 1 << 24;
const RESET_CMD: u32 = 1 << 25;
const RESET_DAT: u32 = 1 << 26;

// Interrupt status.
const DONE_CMD: u32 = 1 << 0;
const DONE_DATA: u32 = 1 << 1;
const WRITE_READY: u32 = 1 << 4;
const READ_READY: u32 = 1 << 5;
const ERROR: u32 = 1 << 15;
const ERR_CMD_TIMEOUT: u32 = 1 << 16;
const ERR_DATA_TIMEOUT: u32 = 1 << 20;
const ALL: u32 = 0xFFFF_FFFF;

/// Host control 2's 1.8 V signalling enable. Cleared: the card is driven at
/// 3.3 V, default speed.
const HOST2_1V8: u32 = 1 << 19;

/// Card status (R1, Physical Layer 4.10.1): the error bits. Everything in
/// 31-26, 24-19, 16, 15 and 3; not bit 25 (card is locked - a state, and
/// a locked card refuses data commands with ILLEGAL_COMMAND anyway) nor
/// the state and ready bits below.
pub const STATUS_ERRORS: u32 = 0xFDF9_8008;
/// The card status's ready-for-data bit and current-state field.
pub const STATUS_READY: u32 = 1 << 8;
pub const STATE_TRAN: u32 = 4;
/// Auto CMD12's response: SDHCI keeps it in the top response word (2.2.7).
const AUTO_RESPONSE: usize = RESPONSE + 12;
/// How long the card may stay busy programming after a write. The Physical
/// Layer gives 250 ms for a standard-capacity card's block and 500 ms for
/// SDXC (4.6.2.2); a second covers both with room.
const PROGRAM_US: u64 = 1_000_000;

/// The data phase of a command.
pub enum Data<'b> {
    None,
    Read(&'b mut [u8]),
    Write(&'b [u8]),
}

impl Data<'_> {
    fn len(&self) -> Option<usize> {
        match self {
            Data::None => None,
            Data::Read(b) => Some(b.len()),
            Data::Write(b) => Some(b.len()),
        }
    }
}

/// The response a command expects (Physical Layer 4.9).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Resp {
    None,
    /// R1, R6, R7: 48 bits with index and CRC.
    R1,
    /// R1 with busy on DAT0 afterwards.
    R1b,
    /// R2: the 136-bit CID or CSD.
    R2,
    /// R3: OCR, no index or CRC.
    R3,
}

/// Microseconds, for timeouts. This must be a pure clock read: never poll
/// another device or run network callbacks during programmed card I/O.
pub trait Clock {
    fn micros(&self) -> u64;
}

/// The identified card.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Card {
    pub rca: u32,
    /// SDHC/SDXC: commands address 512-byte blocks rather than bytes.
    pub block_addressing: bool,
    pub sectors: u64,
    /// The CID's product name (5 ASCII bytes) and manufacturer id, for
    /// the log - which card answered, not just that one did.
    pub name: [u8; 5],
    pub manufacturer: u8,
}

/// Controller/card evidence captured before error recovery clears registers.
#[derive(Clone, Copy, Default)]
pub struct Diagnostic {
    pub command: u32,
    pub argument: u32,
    pub blocks: u32,
    pub interrupt: u32,
    pub present: u32,
    pub auto_error: u32,
    pub response: u32,
}
impl core::fmt::Debug for Diagnostic {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "CMD{} arg={:#010x} blocks={} interrupt={:#010x} present={:#010x} auto={:#06x} R1={:#010x}",
            self.command, self.argument, self.blocks, self.interrupt, self.present, self.auto_error, self.response)
    }
}

pub struct Emmc2<'a, B: Bus, C: Clock> {
    bus: &'a B,
    clock: &'a C,
    base: usize,
    base_hz: u32,
    /// What the last `set_clock` actually achieved, in Hz: the divider is
    /// whole, so the card rarely runs at the figure asked for. Kept
    /// because it was computed and thrown away, which left the kernel
    /// unable to report the card's clock on this board at all - it had to
    /// say "not reported" rather than name the 25 MHz that was requested
    /// and not the ~21-25 that resulted (kernel/src/sd_emmc2.rs).
    data_hz: u32,
    error: Cell<Option<Diagnostic>>,
}

/// What `new` found, for the log.
#[derive(Clone, Copy, Debug)]
pub struct Controller {
    /// Host controller specification version, 0 = 1.00 ... 2 = 3.00.
    pub spec: u8,
    pub vendor: u8,
    pub base_hz: u32,
    pub present: u32,
}

impl<'a, B: Bus, C: Clock> Emmc2<'a, B, C> {
    /// Reset the controller, power the bus at 3.3 V and start the card
    /// clock at 400 kHz, ready for identification. `firmware_hz` is the
    /// firmware's EMMC2 clock, or 0 if it gave none.
    pub fn new(bus: &'a B, clock: &'a C, base: usize, firmware_hz: u32) -> Result<(Self, Controller), &'static str> {
        let version = bus.read(base + VERSION) >> 16;
        let caps = bus.read(base + CAPABILITIES);
        // Capabilities bits 8-15: base clock in MHz (8 bits from 3.00 on).
        let caps_hz = ((caps >> 8) & 0xFF) * 1_000_000;
        let base_hz = if firmware_hz != 0 {
            firmware_hz
        } else if caps_hz != 0 {
            caps_hz
        } else {
            100_000_000
        };
        let mut h = Self { bus, clock, base, base_hz, data_hz: 0, error: Cell::new(None) };
        h.write(CLOCK, RESET_ALL);
        h.wait_clear(CLOCK, RESET_ALL | RESET_CMD | RESET_DAT, 100_000, "emmc2: reset did not finish")?;
        // 3.3 V signalling, then bus power: the order the specification's
        // power-up sequence (3.3) gives.
        h.write(HOST2, h.read(HOST2) & !HOST2_1V8);
        h.write(HOST, POWER_3V3);
        // Every status visible, none signalled: polled.
        h.write(SIGNAL_ENABLE, 0);
        h.write(STATUS_ENABLE, ALL);
        h.write(STATUS, ALL);
        h.set_clock(400_000)?;
        let info = Controller {
            spec: (version & 0xFF) as u8,
            vendor: (version >> 8) as u8,
            base_hz,
            present: h.read(PRESENT),
        };
        Ok((h, info))
    }

    pub fn last_error(&self) -> Option<Diagnostic> { self.error.get() }

    fn remember_error(&self) {
        if self.error.get().is_none() {
            self.error.set(Some(Diagnostic {
                command: self.read(COMMAND) >> 24 & 0x3f,
                argument: self.read(ARGUMENT),
                blocks: self.read(BLOCK) >> 16,
                interrupt: self.read(STATUS),
                present: self.read(PRESENT),
                auto_error: self.read(HOST2) & 0xffff,
                response: self.read(RESPONSE),
            }));
        }
    }

    fn read(&self, reg: usize) -> u32 {
        self.bus.read(self.base + reg)
    }
    fn write(&self, reg: usize, v: u32) {
        self.bus.write(self.base + reg, v)
    }

    fn wait_clear(&self, reg: usize, bits: u32, us: u64, what: &'static str) -> Result<(), &'static str> {
        let deadline = self.clock.micros() + us;
        while self.read(reg) & bits != 0 {
            if self.clock.micros() > deadline {
                return Err(what);
            }
        }
        Ok(())
    }

    fn delay(&self, us: u64) {
        let until = self.clock.micros() + us;
        while self.clock.micros() < until {
            core::hint::spin_loop();
        }
    }

    /// The divided clock (SDHCI 3.00, 10-bit divider): card clock = base /
    /// (2 N), or base for N = 0; never faster than asked. The card clock
    /// is stopped while the divider changes (3.2.3).
    pub fn set_clock(&mut self, hz: u32) -> Result<u32, &'static str> {
        let n = self.base_hz.div_ceil(2 * hz.max(1)).min(0x3FF);
        let c = self.read(CLOCK) & !(CLOCK_CARD | 0xFFC0 | 0xF_0000);
        self.write(CLOCK, c);
        self.write(CLOCK, c | CLOCK_INTERNAL | TIMEOUT_MAX | (n & 0xFF) << 8 | ((n >> 8) & 3) << 6);
        self.wait_set(CLOCK, CLOCK_STABLE, 100_000, "emmc2: clock not stable")?;
        self.write(CLOCK, self.read(CLOCK) | CLOCK_CARD);
        // At least 74 card clocks before the first command (Physical Layer
        // 6.4.1): 2 ms is 800 of them at 400 kHz.
        self.delay(2_000);
        self.data_hz = if n == 0 { self.base_hz } else { self.base_hz / (2 * n) };
        Ok(self.data_hz)
    }

    /// The clock the card is actually running at, in Hz, as the last
    /// `set_clock` achieved it; 0 before any has been set.
    pub fn data_hz(&self) -> u32 {
        self.data_hz
    }

    fn wait_set(&self, reg: usize, bit: u32, us: u64, what: &'static str) -> Result<(), &'static str> {
        let deadline = self.clock.micros() + us;
        while self.read(reg) & bit == 0 {
            if self.clock.micros() > deadline {
                return Err(what);
            }
        }
        Ok(())
    }

    /// Wait for `bit` in the interrupt status, then clear it. An error bit
    /// instead resets the command and data lines, which the specification
    /// requires before the next command (3.10), and fails.
    fn wait(&self, bit: u32, what: &'static str) -> Result<(), &'static str> {
        let deadline = self.clock.micros() + 1_000_000;
        loop {
            let s = self.read(STATUS);
            if s & ERROR != 0 {
                self.remember_error();
                self.reset_lines();
                return Err(interrupt_error(s));
            }
            if s & bit != 0 {
                self.write(STATUS, bit);
                return Ok(());
            }
            if self.clock.micros() > deadline {
                self.remember_error();
                self.reset_lines();
                return Err(what);
            }
        }
    }

    /// Send a command; with `read`, read whole 512-byte blocks into it.
    /// The response words as the controller holds them (for R2, CSD/CID
    /// bits 8-127, the CRC byte dropped: SDHCI 2.2.7).
    pub fn command(&mut self, index: u32, arg: u32, resp: Resp, read: Option<&mut [u8]>) -> Result<[u32; 4], &'static str> {
        self.transfer(index, arg, resp, match read {
            Some(b) => Data::Read(b),
            None => Data::None,
        })
    }

    /// Send a command with any data phase. A write's blocks go out only
    /// after the card's answer to the command shows no error: a card that
    /// refuses (write protected, address out of range) takes no data, and
    /// the controller, still expecting to send it, has its lines reset.
    pub fn transfer(&mut self, index: u32, arg: u32, resp: Resp, data: Data) -> Result<[u32; 4], &'static str> {
        self.error.set(None);
        let r = self.transfer_inner(index, arg, resp, data);
        if r.is_err() { self.remember_error(); }
        r
    }

    fn transfer_inner(&mut self, index: u32, arg: u32, resp: Resp, mut data: Data) -> Result<[u32; 4], &'static str> {
        let busy = data.len().is_some() || resp == Resp::R1b;
        self.wait_clear(PRESENT, if busy { INHIBIT_CMD | INHIBIT_DAT } else { INHIBIT_CMD }, 100_000, "emmc2: controller busy")?;
        self.write(STATUS, ALL);
        let mut cmd = (index & 0x3F) << 24
            | match resp {
                Resp::None => 0,
                Resp::R2 => CMD_RESP_136 | CMD_CRC,
                Resp::R3 => CMD_RESP_48,
                Resp::R1 => CMD_RESP_48 | CMD_CRC | CMD_INDEX,
                Resp::R1b => CMD_RESP_48_BUSY | CMD_CRC | CMD_INDEX,
            };
        if let Some(len) = data.len() {
            if len == 0 || len % SECTOR != 0 || len / SECTOR > 0xFFFF {
                return Err("emmc2: transfer not whole sectors");
            }
            let blocks = (len / SECTOR) as u32;
            self.write(BLOCK, blocks << 16 | SECTOR as u32);
            cmd |= CMD_DATA | TM_BLOCK_COUNT;
            if matches!(data, Data::Read(_)) {
                cmd |= TM_READ;
            }
            if blocks > 1 {
                cmd |= TM_MULTI | TM_AUTO_CMD12;
            }
        }
        self.write(ARGUMENT, arg);
        self.write(COMMAND, cmd);
        self.wait(DONE_CMD, "emmc2: command timed out")?;
        let r = core::array::from_fn(|k| self.read(RESPONSE + 4 * k));
        match &mut data {
            Data::Read(buf) => {
                for block in buf.chunks_mut(SECTOR) {
                    self.wait(READ_READY, "emmc2: read timed out")?;
                    for w in block.chunks_mut(4) {
                        w.copy_from_slice(&self.read(DATA).to_le_bytes());
                    }
                }
                self.wait(DONE_DATA, "emmc2: read did not finish")?;
            }
            Data::Write(buf) => {
                if r[0] & STATUS_ERRORS != 0 {
                    self.remember_error();
                    self.reset_lines();
                    return Err("emmc2: card refused the write");
                }
                for block in buf.chunks(SECTOR) {
                    self.wait(WRITE_READY, "emmc2: write buffer never ready")?;
                    for w in block.chunks(4) {
                        self.write(DATA, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
                    }
                }
                // Transfer complete for a write comes after the card has
                // released busy on DAT0 (SDHCI 2.2.17), so this waits out
                // the programming of the last block as well.
                self.wait(DONE_DATA, "emmc2: write did not finish")?;
                if buf.len() > SECTOR && self.read(AUTO_RESPONSE) & STATUS_ERRORS != 0 {
                    return Err("emmc2: card reported an error stopping the write");
                }
            }
            Data::None if resp == Resp::R1b => self.wait(DONE_DATA, "emmc2: card stayed busy")?,
            Data::None => {}
        }
        Ok(r)
    }

    /// Reset the command and data lines, as an error requires before the
    /// next command (SDHCI 3.10).
    fn reset_lines(&self) {
        self.write(STATUS, ALL);
        self.write(CLOCK, self.read(CLOCK) | RESET_CMD | RESET_DAT);
        let _ = self.wait_clear(CLOCK, RESET_CMD | RESET_DAT, 100_000, "");
    }

    fn app_command(&mut self, rca: u32, index: u32, arg: u32, resp: Resp) -> Result<[u32; 4], &'static str> {
        self.command(55, rca << 16, Resp::R1, None)?;
        self.command(index, arg, resp, None)
    }

    /// Identify the card and leave it selected, 4 bits wide, at 25 MHz
    /// (Physical Layer 4.2, figure 4-2): CMD0, CMD8, ACMD41 until ready,
    /// CMD2, CMD3, CMD9, CMD7, ACMD6, CMD16.
    pub fn identify(&mut self) -> Result<Card, &'static str> {
        // Identification runs at no more than 400 kHz (4.2), whatever the
        // clock was left at.
        self.write(HOST, self.read(HOST) & !HOST_4BIT);
        self.set_clock(400_000)?;
        self.command(0, 0, Resp::None, None)?;
        // CMD8: 2.7-3.6 V, check pattern 0xAA. No answer is a version 1
        // card (or none at all, which ACMD41 then finds).
        let v2 = match self.command(8, 0x1AA, Resp::R1, None) {
            Ok(r) if r[0] & 0xFFF == 0x1AA => true,
            Ok(_) => return Err("emmc2: card rejected 3.3 V (CMD8)"),
            Err(_) => false,
        };
        // ACMD41: high capacity supported if v2; 3.2-3.4 V window. Up to a
        // second of busy (4.2.3).
        let arg = if v2 { 1 << 30 } else { 0 } | 0x0030_0000;
        let deadline = self.clock.micros() + 1_000_000;
        let ocr = loop {
            let ocr = self.app_command(0, 41, arg, Resp::R3).map_err(|_| "emmc2: no card (ACMD41)")?[0];
            if ocr & (1 << 31) != 0 {
                break ocr;
            }
            if self.clock.micros() > deadline {
                return Err("emmc2: card never left busy (ACMD41)");
            }
            self.delay(10_000);
        };
        let block_addressing = v2 && ocr & (1 << 30) != 0;
        let cid = self.command(2, 0, Resp::R2, None)?;
        let rca = self.command(3, 0, Resp::R1, None)?[0] >> 16;
        let csd = self.command(9, rca << 16, Resp::R2, None)?;
        let sectors = csd_sectors(csd).ok_or("emmc2: CSD structure not understood")?;
        self.command(7, rca << 16, Resp::R1b, None)?;
        self.app_command(rca, 6, 2, Resp::R1)?;
        self.write(HOST, self.read(HOST) | HOST_4BIT);
        if !block_addressing {
            self.command(16, SECTOR as u32, Resp::R1, None)?;
        }
        self.set_clock(25_000_000)?;
        let (name, manufacturer) = cid_name(cid);
        Ok(Card { rca, block_addressing, sectors, name, manufacturer })
    }

    /// Read `buf.len() / 512` sectors from `sector`: one CMD18 with an
    /// automatic CMD12 for several, CMD17 for one.
    pub fn read_sectors(&mut self, card: &Card, sector: u64, buf: &mut [u8]) -> Result<(), &'static str> {
        let n = (buf.len() / SECTOR) as u64;
        if sector.checked_add(n).is_none_or(|end| end > card.sectors) {
            return Err("emmc2: read past the end of the card");
        }
        let arg = if card.block_addressing { sector } else { sector * SECTOR as u64 };
        let arg = u32::try_from(arg).map_err(|_| "emmc2: address too large")?;
        // At most 65535 blocks in one command (the block count register).
        let index = if n > 1 { 18 } else { 17 };
        self.command(index, arg, Resp::R1, Some(buf)).map(|_| ())
    }

    /// Write `buf.len() / 512` sectors at `sector`: CMD24 for one, CMD25
    /// with an automatic CMD12 for several. Returns once the card has
    /// programmed them and is ready again with no error in its status
    /// ([`Emmc2::ready`]); any refusal or error is an `Err`, so the
    /// caller's read-back is a second check, not the only one.
    pub fn write_sectors(&mut self, card: &Card, sector: u64, buf: &[u8]) -> Result<(), &'static str> {
        let n = (buf.len() / SECTOR) as u64;
        if buf.is_empty() || !buf.len().is_multiple_of(SECTOR) {
            return Err("emmc2: write not whole sectors");
        }
        if sector.checked_add(n).is_none_or(|end| end > card.sectors) {
            return Err("emmc2: write past the end of the card");
        }
        let arg = if card.block_addressing { sector } else { sector * SECTOR as u64 };
        let arg = u32::try_from(arg).map_err(|_| "emmc2: address too large")?;
        let index = if n > 1 { 25 } else { 24 };
        self.transfer(index, arg, Resp::R1, Data::Write(buf))?;
        self.ready(card)
    }

    /// Core owning the card, between operations only. Wait for acknowledged
    /// writes, send CMD0, then reset/stop the controller before firmware boots.
    /// Even after a card error the host reset is attempted, with bounded waits.
    /// No FAT writes, mailbox calls or network service points are involved.
    pub fn prepare_reset(&mut self, card: &Card) -> Result<(), &'static str> {
        let ready = self.ready(card);
        if ready.is_err() { self.reset_lines(); }
        let idle = self.command(0, 0, Resp::None, None).map(|_| ());
        self.write(SIGNAL_ENABLE, 0);
        self.write(CLOCK, RESET_ALL);
        let reset = self.wait_clear(CLOCK, RESET_ALL | RESET_CMD | RESET_DAT,
            100_000, "emmc2: reset before reboot timed out");
        self.write(STATUS, ALL);
        ready.and(idle).and(reset)
    }

    /// CMD13 until the card is back in the transfer state and ready for
    /// data, failing on any error bit in its status or after
    /// [`PROGRAM_US`]. A card still programming answers state 7 (prg).
    pub fn ready(&mut self, card: &Card) -> Result<(), &'static str> {
        let deadline = self.clock.micros() + PROGRAM_US;
        loop {
            let status = self.command(13, card.rca << 16, Resp::R1, None)?[0];
            if status & STATUS_ERRORS != 0 {
                self.remember_error();
                return Err("emmc2: card status reports an error");
            }
            if status & STATUS_READY != 0 && (status >> 9) & 0xF == STATE_TRAN {
                return Ok(());
            }
            if self.clock.micros() > deadline {
                self.remember_error();
                return Err("emmc2: card never finished programming");
            }
            self.delay(100);
        }
    }
}

/// SDHCI error interrupt bits, decoded independently of the summary bit.
fn interrupt_error(status: u32) -> &'static str {
    if status & ERR_CMD_TIMEOUT != 0 { "emmc2: command timeout" }
    else if status & (1 << 17) != 0 { "emmc2: command CRC error" }
    else if status & (1 << 18) != 0 { "emmc2: command end-bit error" }
    else if status & (1 << 19) != 0 { "emmc2: command index error" }
    else if status & ERR_DATA_TIMEOUT != 0 { "emmc2: data timeout" }
    else if status & (1 << 21) != 0 { "emmc2: data CRC error" }
    else if status & (1 << 22) != 0 { "emmc2: data end-bit error" }
    else if status & (1 << 23) != 0 { "emmc2: current limit error" }
    else if status & (1 << 24) != 0 { "emmc2: auto CMD12 error" }
    else { "emmc2: controller error (see interrupt status)" }
}

/// The 128-bit register a long response carries, with its bits where the
/// SD specification numbers them: SDHCI holds bits 8-127 in the four
/// response words (the CRC and end bit, 0-7, are not kept).
fn long(r: [u32; 4]) -> u128 {
    (r[0] as u128 | (r[1] as u128) << 32 | (r[2] as u128) << 64 | (r[3] as u128) << 96) << 8
}

fn bits(v: u128, hi: u32, lo: u32) -> u64 {
    ((v >> lo) & ((1u128 << (hi - lo + 1)) - 1)) as u64
}

/// The card's size in sectors from its CSD (Physical Layer 5.3): version
/// 1.0 (standard capacity) or 2.0 (high and extended capacity).
pub fn csd_sectors(r: [u32; 4]) -> Option<u64> {
    let csd = long(r);
    match bits(csd, 127, 126) {
        0 => {
            let c_size = bits(csd, 73, 62);
            let mult = bits(csd, 49, 47);
            let read_bl_len = bits(csd, 83, 80);
            let bytes = (c_size + 1) << (mult + 2 + read_bl_len);
            Some(bytes / SECTOR as u64)
        }
        1 => Some((bits(csd, 69, 48) + 1) * 1024),
        _ => None,
    }
}

/// The CID's product name (bits 64-103) and manufacturer id (120-127).
pub fn cid_name(r: [u32; 4]) -> ([u8; 5], u8) {
    let cid = long(r);
    let name = core::array::from_fn(|k| bits(cid, 103 - 8 * k as u32, 96 - 8 * k as u32) as u8);
    (name, bits(cid, 127, 120) as u8)
}

/// A primary MBR entry: type, first sector, sector count. None for an
/// empty entry or a sector 0 without the 0x55AA signature.
pub fn mbr_entry(mbr: &[u8; SECTOR], n: usize) -> Option<(u8, u64, u64)> {
    if n >= 4 || mbr[510] != 0x55 || mbr[511] != 0xAA {
        return None;
    }
    let e = &mbr[446 + 16 * n..446 + 16 * n + 16];
    let word = |o: usize| u32::from_le_bytes([e[o], e[o + 1], e[o + 2], e[o + 3]]) as u64;
    let (ty, first, count) = (e[4], word(8), word(12));
    (ty != 0 && count != 0).then_some((ty, first, count))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::RefCell, collections::BTreeMap};

    #[derive(Default)]
    struct State {
        regs: BTreeMap<usize, u32>,
        commands: std::vec::Vec<u32>,
        words: usize,
        total: usize,
        fail_word: Option<usize>,
        error: u32,
    }
    struct Model { state: RefCell<State>, time: Cell<u64> }
    impl Model {
        fn new() -> Self { Self { state: RefCell::new(State::default()), time: Cell::new(0) } }
    }
    impl Clock for Model {
        fn micros(&self) -> u64 { let t = self.time.get() + 10; self.time.set(t); t }
    }
    impl Bus for Model {
        fn read(&self, reg: usize) -> u32 {
            let s = self.state.borrow();
            if reg == STATUS && s.fail_word.is_some_and(|w| s.words >= w) {
                return ERROR | s.error;
            }
            *s.regs.get(&reg).unwrap_or(&0)
        }
        fn write(&self, reg: usize, v: u32) {
            let mut s = self.state.borrow_mut();
            match reg {
                CLOCK => { s.regs.insert(reg, (v & !(RESET_ALL | RESET_CMD | RESET_DAT)) | CLOCK_STABLE); }
                STATUS => { let old = *s.regs.get(&STATUS).unwrap_or(&0); s.regs.insert(STATUS, old & !v); }
                COMMAND => {
                    s.regs.insert(reg, v);
                    s.commands.push(v >> 24 & 0x3f);
                    s.words = 0;
                    s.total = (*s.regs.get(&BLOCK).unwrap_or(&0) >> 16) as usize * SECTOR / 4;
                    s.regs.insert(RESPONSE, if v >> 24 & 0x3f == 13 { STATUS_READY | STATE_TRAN << 9 } else { 0 });
                    s.regs.insert(STATUS, DONE_CMD | if v & CMD_DATA != 0 { WRITE_READY } else { 0 });
                }
                DATA => {
                    s.words += 1;
                    if s.words.is_multiple_of(SECTOR / 4) {
                        let bit = if s.words == s.total { DONE_DATA } else { WRITE_READY };
                        let old = *s.regs.get(&STATUS).unwrap_or(&0);
                        s.regs.insert(STATUS, old | bit);
                    }
                }
                _ => { s.regs.insert(reg, v); }
            }
        }
    }
    fn card() -> Card { Card { rca: 1, block_addressing: true, sectors: 1 << 20, name: *b"MODEL", manufacturer: 0 } }

    #[test]
    fn first_64k_command_and_reboot_drain_complete_without_interleaved_commands() {
        let m = Model::new();
        let (mut h, _) = Emmc2::new(&m, &m, 0, 100_000_000).unwrap();
        h.write_sectors(&card(), 12345, &[0x39; 65536]).unwrap();
        assert_eq!(m.state.borrow().commands, [25, 13]);
        assert!(h.last_error().is_none());
        h.prepare_reset(&card()).unwrap();
        assert_eq!(m.state.borrow().commands, [25, 13, 13, 0]);
        assert_eq!(m.read(CLOCK) & CLOCK_CARD, 0);
    }

    #[test]
    fn capture_each_sdhci_error_before_reset_clears_it() {
        for (bit, why) in [(16, "command timeout"), (17, "command CRC"),
            (18, "command end-bit"), (19, "command index"), (20, "data timeout"),
            (21, "data CRC"), (22, "data end-bit"), (24, "auto CMD12")] {
            let m = Model::new();
            let (mut h, _) = Emmc2::new(&m, &m, 0, 100_000_000).unwrap();
            // A card error after the first block of the first 64 KiB CMD25.
            { let mut s = m.state.borrow_mut(); s.fail_word = Some(SECTOR / 4); s.error = 1 << bit; }
            let error = h.write_sectors(&card(), 12345, &[0x39; 65536]).unwrap_err();
            assert!(error.contains(why), "{error}");
            let d = h.last_error().unwrap();
            assert_eq!(d.command, 25);
            assert_eq!(d.argument, 12345);
            assert_eq!(d.blocks, 128);
            assert_eq!(d.interrupt, ERROR | 1 << bit);
        }
    }

    #[test]
    fn failed_card_still_gets_a_bounded_controller_reset_before_reboot() {
        let m = Model::new();
        let (mut h, _) = Emmc2::new(&m, &m, 0, 100_000_000).unwrap();
        { let mut s = m.state.borrow_mut(); s.fail_word = Some(0); s.error = ERR_DATA_TIMEOUT; }
        assert!(h.prepare_reset(&card()).is_err());
        assert_eq!(m.read(CLOCK) & CLOCK_CARD, 0);
        assert_eq!(m.read(SIGNAL_ENABLE), 0);
        assert!(m.time.get() < 2_000_000);
    }
}
