//! An SD memory card: the card's side of the SD bus protocol, over a
//! `BlockDevice` that holds its sectors.
//!
//! icom-emu does not have this to port: its SDHI (hw/rza1/sdhi.c) hangs
//! QEMU's own sd-card off an sd-bus, and that is GPL, so it stays out.
//! mmc.c (the MMCIF, which the firmware never uses) has a permissive card
//! of its own, but it answers every command whatever state the card is in
//! and its CSD is approximate. This one is written from the SD Physical
//! Layer Simplified Specification (v9.10, sections 4.3-4.10 and 5): the
//! card states, the responses each command gives, and the registers a
//! driver reads to size the card. Renesas' SD driver (the one the IC-7300
//! links) checks the state bits in R1 and sizes the card from the CSD, so
//! those are exact; the CID is plausible and nothing reads it closely.
//!
//! It is radio-agnostic and host-controller-agnostic: the SDHI model
//! calls `command`, then moves data with `read_data` / `write_data`.
//!
//! Capacity decides the card type, as on real cards: up to 2 GiB it is a
//! standard-capacity card (CSD 1.0, byte addresses, CCS=0 in ACMD41's
//! OCR); above, SDHC (CSD 2.0, block addresses). A driver that handles
//! only one would fail on a real card of the other kind as well.

/// The bytes in one sector, the only block length an SDHC card supports
/// and the one a standard card is driven with (CMD16 512).
pub const BLOCK: usize = 512;

use core::task::Poll;

/// Where the card's sectors live: an image file on the build host, the
/// Pi's own SD card in the hypervisor.
pub trait BlockDevice {
    /// Sectors available.
    fn blocks(&self) -> u32;
    fn read(&mut self, lba: u32, buf: &mut [u8; BLOCK]) -> Result<(), ()>;
    fn write(&mut self, lba: u32, buf: &[u8; BLOCK]) -> Result<(), ()>;
    /// An asynchronous medium may retain a request and return Pending. The
    /// controller retries with the same sector/buffer while the CPU runs.
    fn poll_read(&mut self, lba: u32, buf: &mut [u8; BLOCK]) -> Poll<Result<(), ()>> {
        Poll::Ready(self.read(lba, buf))
    }
    fn poll_write(&mut self, lba: u32, buf: &[u8; BLOCK]) -> Poll<Result<(), ()>> {
        Poll::Ready(self.write(lba, buf))
    }
    /// Abandon the card-side transfer. A host operation already submitted
    /// may finish, but its response must not acknowledge a later command.
    fn cancel(&mut self) {}
    /// The write-protect switch.
    fn read_only(&self) -> bool {
        false
    }
}

/// What a command answered with. `None` from `command` is no response
/// at all: the host times out (ERR6 on the SDHI).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// R1, R1b, R3, R6, R7: the 32-bit payload, bits [39:8] of the token.
    Short(u32),
    /// R2 (CID or CSD): the 128-bit register, bits [127:1] plus the end
    /// bit; a host keeps [127:8].
    Long(u128),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Idle = 0,
    Ready = 1,
    Ident = 2,
    Stby = 3,
    Tran = 4,
    Data = 5,
    Rcv = 6,
    Prg = 7,
    Dis = 8,
    /// CMD15: the card ignores everything until power-cycled. A host never
    /// sees this value (an inactive card does not answer).
    Ina = 15,
}

// Card status bits (spec table 4-42).
const OUT_OF_RANGE: u32 = 1 << 31;
const ADDRESS_ERROR: u32 = 1 << 30;
const BLOCK_LEN_ERROR: u32 = 1 << 29;
const WP_VIOLATION: u32 = 1 << 26;
const ILLEGAL_COMMAND: u32 = 1 << 22;
const ERROR: u32 = 1 << 19;
const READY_FOR_DATA: u32 = 1 << 8;
const APP_CMD: u32 = 1 << 5;
/// Bits cleared by the status read that reports them (clear condition
/// "C"); the rest are live.
const CLEAR_ON_READ: u32 = OUT_OF_RANGE | ADDRESS_ERROR | BLOCK_LEN_ERROR | WP_VIOLATION | ERROR;

/// OCR: 2.7-3.6 V window, as every card offers.
const OCR_VOLTAGE: u32 = 0x00ff_8000;
const OCR_BUSY_DONE: u32 = 1 << 31;
const OCR_CCS: u32 = 1 << 30;

const SDSC_LIMIT: u64 = 2 << 30;

#[derive(Clone, Copy)]
enum Data {
    None,
    /// CMD17/18: sectors from `lba`; `left` None = until CMD12.
    Read { lba: u32, left: Option<u32> },
    /// CMD24/25.
    Write { lba: u32, left: Option<u32> },
    /// A register read on the data lines (SCR, SD status, CMD6).
    Reg { bytes: [u8; 64], len: usize, pos: usize },
}

pub struct SdCard {
    dev: &'static mut dyn BlockDevice,
    state: State,
    rca: u16,
    app: bool,
    status: u32,
    sdhc: bool,
    data: Data,
    wbuf: [u8; BLOCK],
    wpos: usize,
    rbuf: [u8; BLOCK],
    rpos: usize,
    rlen: usize,
    bus_width_4: bool,
    /// VDD off (the IC-9700's SDPWS, P5_7, low): the card answers nothing.
    /// Every board but a cold-power IC-9700 leaves it powered.
    unpowered: bool,
}

impl SdCard {
    pub fn new(dev: &'static mut dyn BlockDevice) -> SdCard {
        let sdhc = dev.blocks() as u64 * BLOCK as u64 > SDSC_LIMIT;
        SdCard {
            dev,
            state: State::Idle,
            rca: 0,
            app: false,
            status: 0,
            sdhc,
            data: Data::None,
            wbuf: [0; BLOCK],
            wpos: 0,
            rbuf: [0; BLOCK],
            rpos: 0,
            rlen: 0,
            bus_width_4: false,
            unpowered: false,
        }
    }

    /// Card VDD. Off loses everything but the medium; on is a power-on
    /// reset (SD physical layer 6.4.1: the card starts in idle, RCA 0, 1-bit
    /// bus), so a host must enumerate it again from CMD0. Before 24 Dec 2026
    /// the card was powered for ever, and an image that never raised SDPWS
    /// or skipped enumeration after a power cycle read its card in hv.
    pub fn set_power(&mut self, on: bool) {
        if on == !self.unpowered { return; }
        self.reset();
        self.unpowered = !on;
    }

    pub fn powered(&self) -> bool { !self.unpowered }

    /// CMD0, and power-on: everything but the medium.
    fn reset(&mut self) {
        self.dev.cancel();
        self.state = State::Idle;
        self.rca = 0;
        self.app = false;
        self.status = 0;
        self.data = Data::None;
        self.wpos = 0;
        self.rlen = 0;
        self.bus_width_4 = false;
    }

    pub fn state(&self) -> State {
        self.state
    }

    pub fn read_only(&self) -> bool {
        self.dev.read_only()
    }

    pub fn is_sdhc(&self) -> bool {
        self.sdhc
    }

    pub fn bus_width_4(&self) -> bool {
        self.bus_width_4
    }

    /// Sectors the CSD advertises: the device's, rounded down to what the
    /// CSD can express.
    pub fn capacity_blocks(&self) -> u32 {
        let (c_size, mult, bl_len) = self.csd_size();
        if self.sdhc {
            (c_size + 1) * 1024
        } else {
            (((c_size as u64 + 1) << (mult + 2)) << bl_len >> 9) as u32
        }
    }

    /// C_SIZE, C_SIZE_MULT, READ_BL_LEN for the device's size.
    fn csd_size(&self) -> (u32, u32, u32) {
        let blocks = self.dev.blocks();
        if self.sdhc {
            // Units of 512 KiB, 22 bits.
            return ((blocks / 1024).clamp(1, 1 << 22) - 1, 0, 9);
        }
        // CSD 1.0: (C_SIZE+1) * 2^(MULT+2) * 2^READ_BL_LEN, C_SIZE < 4096.
        // A 1 GiB card is 512-byte blocks at MULT 7; a 2 GiB card needs
        // READ_BL_LEN 10, which is how real 2 GB cards say it.
        let bytes = blocks as u64 * BLOCK as u64;
        for bl_len in 9..=10u32 {
            for mult in 0..=7u32 {
                let unit = 1u64 << (mult + 2 + bl_len);
                if bytes / unit <= 4096 {
                    return (((bytes / unit) as u32).max(1) - 1, mult, bl_len);
                }
            }
        }
        (4095, 7, 10)
    }

    fn csd(&self) -> u128 {
        let (c_size, mult, bl_len) = self.csd_size();
        // Fields common to both versions: TAAC, NSAC, TRAN_SPEED 25 MHz
        // (0x32), CCC 0x5b5 (classes 0,2,4,5,7,8,10), the erase and write
        // parameters every SanDisk of the era reports.
        let mut r: u128 = 0;
        if self.sdhc {
            r |= 1u128 << 126; // CSD_STRUCTURE 1
            r |= 0x0eu128 << 112; // TAAC
            r |= 0x5bu128 << 88 | 0x5u128 << 84; // CCC 0x5b5 (top 8 + low 4)
            r |= 0x32u128 << 96; // TRAN_SPEED
            r |= 9u128 << 80; // READ_BL_LEN
            r |= (c_size as u128) << 48;
            r |= 1u128 << 46; // ERASE_BLK_EN
            r |= 0x7fu128 << 39; // SECTOR_SIZE
            r |= 2u128 << 26; // R2W_FACTOR
            r |= 9u128 << 22; // WRITE_BL_LEN
        } else {
            r |= 0x26u128 << 112; // TAAC
            r |= 0x32u128 << 96;
            r |= 0x5bu128 << 88 | 0x5u128 << 84;
            r |= (bl_len as u128) << 80;
            r |= (c_size as u128) << 62;
            r |= 0b110110u128 << 50; // VDD_R/W currents
            r |= (mult as u128) << 47;
            r |= 1u128 << 46;
            r |= 0x7fu128 << 39;
            r |= 2u128 << 26;
            r |= (bl_len as u128) << 22;
        }
        with_crc(r)
    }

    fn cid() -> u128 {
        // Manufacturer 0x1b, OEM "SM", product "IHVSD", revision 1.0,
        // serial 1, made 2026-11. Arbitrary: drivers print it at most.
        let mut r: u128 = 0x1bu128 << 120;
        r |= (u16::from_be_bytes(*b"SM") as u128) << 104;
        let mut pnm: u128 = 0;
        for b in b"IHVSD" {
            pnm = pnm << 8 | *b as u128;
        }
        r |= pnm << 64;
        r |= 0x10u128 << 56;
        r |= 1u128 << 24;
        r |= ((26u128) << 4 | 11) << 8;
        with_crc(r)
    }

    fn r1(&mut self) -> Response {
        let v = self.status | (self.state as u32) << 9 | if self.app { APP_CMD } else { 0 } | READY_FOR_DATA;
        self.status &= !CLEAR_ON_READ;
        Response::Short(v)
    }

    fn illegal(&mut self) -> Option<Response> {
        // An illegal command gets no response; the bit shows in the next
        // status read.
        self.status |= ILLEGAL_COMMAND;
        None
    }

    /// The data phase a command left open, if any, has data to read.
    pub fn data_ready(&self) -> bool {
        matches!(self.data, Data::Read { .. } | Data::Reg { .. })
    }

    pub fn wants_data(&self) -> bool {
        matches!(self.data, Data::Write { .. })
    }

    fn lba_of(&self, arg: u32) -> Option<u32> {
        let lba = if self.sdhc {
            arg
        } else {
            if !arg.is_multiple_of(BLOCK as u32) {
                return None;
            }
            arg / BLOCK as u32
        };
        (lba < self.dev.blocks()).then_some(lba)
    }

    fn reg_data(&mut self, src: &[u8]) {
        let mut bytes = [0u8; 64];
        bytes[..src.len()].copy_from_slice(src);
        self.data = Data::Reg { bytes, len: src.len(), pos: 0 };
        self.state = State::Data;
    }

    /// One command on the CMD line. `None`: no response (CMD0, an
    /// illegal command, or a command the card ignores in its state).
    pub fn command(&mut self, idx: u8, arg: u32) -> Option<Response> {
        if self.unpowered { return None; }
        let app = core::mem::replace(&mut self.app, false);
        // Clear the previous command's illegal flag: it is "cleared by the
        // next command", unlike the error bits read clears.
        self.status &= !ILLEGAL_COMMAND;
        if app
            && let Some(r) = self.app_command(idx, arg) {
            return r;
        }
        match (idx, self.state) {
            (0, s) if s != State::Ina => {
                self.reset();
                None
            }
            (8, State::Idle) => {
                // SEND_IF_COND: echo the voltage and check pattern when
                // the voltage is 2.7-3.6 V.
                if (arg >> 8) & 0xf == 1 { Some(Response::Short(arg & 0xfff)) } else { None }
            }
            (2, State::Ready) => {
                self.state = State::Ident;
                Some(Response::Long(Self::cid()))
            }
            (3, State::Ident | State::Stby) => {
                self.rca = 0x4567u16.wrapping_add(self.rca).max(1);
                self.state = State::Stby;
                // R6: RCA, then status bits 23, 22, 19, 12:0.
                let st = self.status | (State::Stby as u32) << 9 | READY_FOR_DATA;
                let r6 = (st >> 8) & 0xc000 | (st >> 6) & 0x2000 | st & 0x1fff;
                Some(Response::Short((self.rca as u32) << 16 | r6))
            }
            (9, State::Stby) if (arg >> 16) as u16 == self.rca => Some(Response::Long(self.csd())),
            (10, State::Stby) if (arg >> 16) as u16 == self.rca => Some(Response::Long(Self::cid())),
            (7, s) => {
                let me = (arg >> 16) as u16 == self.rca && self.rca != 0;
                match s {
                    State::Stby if me => {
                        let r = self.r1();
                        self.state = State::Tran;
                        Some(r)
                    }
                    State::Tran | State::Data | State::Prg if !me => {
                        // Deselected: no response when addressed to another card.
                        self.state = State::Stby;
                        None
                    }
                    State::Tran if me => Some(self.r1()),
                    _ => None,
                }
            }
            (13, State::Stby | State::Tran | State::Data | State::Rcv | State::Prg)
                if (arg >> 16) as u16 == self.rca =>
            {
                Some(self.r1())
            }
            (15, _) => {
                self.state = State::Ina;
                None
            }
            (16, State::Tran) => {
                // SDHC ignores the length; a standard card here runs
                // 512-byte blocks only, which is all the driver asks for.
                if !self.sdhc && arg as usize != BLOCK {
                    self.status |= BLOCK_LEN_ERROR;
                }
                Some(self.r1())
            }
            (6, State::Tran) => {
                // SWITCH_FUNC: 512-bit status. Group 1 offers default and
                // high speed; mode 1 switches. Nothing changes here: the
                // model has no bus clock.
                let mut st = [0u8; 64];
                st[0] = 0;
                st[1] = 100; // max current, mA
                st[13] = 0x03; // group 1 supports functions 0 and 1
                st[16] = if arg & 0xf == 1 { 1 } else { 0 };
                let r = self.r1();
                self.reg_data(&st);
                Some(r)
            }
            (12, State::Data | State::Rcv) => {
                self.dev.cancel();
                let r = self.r1();
                self.data = Data::None;
                self.wpos = 0;
                self.rlen = 0;
                self.state = State::Tran;
                Some(r)
            }
            (17 | 18, State::Tran) => {
                let r;
                match self.lba_of(arg) {
                    Some(lba) => {
                        r = self.r1();
                        self.data = Data::Read { lba, left: if idx == 17 { Some(1) } else { None } };
                        self.rlen = 0;
                        self.state = State::Data;
                    }
                    None => {
                        self.status |= if self.sdhc || arg.is_multiple_of(512) { OUT_OF_RANGE } else { ADDRESS_ERROR };
                        r = self.r1();
                    }
                }
                Some(r)
            }
            (24 | 25, State::Tran) => {
                let r;
                match self.lba_of(arg) {
                    Some(_) if self.dev.read_only() => {
                        self.status |= WP_VIOLATION;
                        r = self.r1();
                    }
                    Some(lba) => {
                        r = self.r1();
                        self.data = Data::Write { lba, left: if idx == 24 { Some(1) } else { None } };
                        self.wpos = 0;
                        self.state = State::Rcv;
                    }
                    None => {
                        self.status |= OUT_OF_RANGE;
                        r = self.r1();
                    }
                }
                Some(r)
            }
            (55, s) if s != State::Ina => {
                if self.state == State::Idle || (arg >> 16) as u16 == self.rca {
                    self.app = true;
                    Some(self.r1())
                } else {
                    None
                }
            }
            _ => self.illegal(),
        }
    }

    /// ACMDs; None means "not an ACMD here, try it as a plain CMD" (the
    /// spec: an unknown ACMD is taken as the CMD of the same number).
    fn app_command(&mut self, idx: u8, arg: u32) -> Option<Option<Response>> {
        Some(match (idx, self.state) {
            (41, State::Idle | State::Ready) => {
                // Inquiry (window 0) leaves the card idle.
                if arg & OCR_VOLTAGE == 0 {
                    return Some(Some(Response::Short(OCR_VOLTAGE)));
                }
                // Never busy once the window is given: a real card takes up
                // to 1 s, and Renesas' driver loops on the busy bit anyway.
                self.state = State::Ready;
                // A host that does not set HCS cannot use an SDHC card:
                // the card stays busy for ever, as a real one does.
                if self.sdhc && arg & OCR_CCS == 0 {
                    self.state = State::Idle;
                    return Some(Some(Response::Short(OCR_VOLTAGE)));
                }
                Some(Response::Short(OCR_BUSY_DONE | if self.sdhc { OCR_CCS } else { 0 } | OCR_VOLTAGE))
            }
            (6, State::Tran) => {
                self.bus_width_4 = arg & 3 == 2;
                self.app = true; // the R1 shows APP_CMD for an ACMD
                let r = self.r1();
                self.app = false;
                Some(r)
            }
            (13, State::Tran) => {
                // SD status: bus width, then zeros apart from speed class
                // 4 (byte 8 = 2) and AU size 4 MB (byte 10 = 0x90).
                let mut st = [0u8; 64];
                st[0] = if self.bus_width_4 { 0x80 } else { 0 };
                st[8] = 2;
                st[10] = 0x90;
                self.app = true;
                let r = self.r1();
                self.app = false;
                self.reg_data(&st);
                Some(r)
            }
            (51, State::Tran) => {
                // SCR: version 2.00 (SD_SPEC 2), security per type,
                // 1- and 4-bit bus.
                let sec = if self.sdhc { 3 } else { 2 };
                let scr = [0x02, (sec << 4) | 0x05, 0, 0, 0, 0, 0, 0];
                self.app = true;
                let r = self.r1();
                self.app = false;
                self.reg_data(&scr);
                Some(r)
            }
            (42, State::Tran) => {
                self.app = true;
                let r = self.r1();
                self.app = false;
                Some(r)
            }
            (22, State::Tran) => {
                // Blocks written in the last multi-block write: all of them.
                self.app = true;
                let r = self.r1();
                self.app = false;
                self.reg_data(&[0, 0, 0, 0]);
                Some(r)
            }
            _ => return None,
        })
    }

    /// A backing-medium failure during this data phase. The host controller
    /// turns it into a data timeout; CMD13 still reports the card's ERROR bit.
    pub fn data_error(&self) -> bool { self.status & ERROR != 0 }

    /// Prepare a controller buffer without blocking on a slow host medium.
    pub fn poll_read_data(&mut self, buf: &mut [u8]) -> Poll<()> {
        if let Data::Read { lba, .. } = self.data
            && self.rlen == 0 {
            match self.dev.poll_read(lba, &mut self.rbuf) {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(Err(())) => { self.status |= ERROR; return Poll::Ready(()); }
                Poll::Ready(Ok(())) => {}
            }
            self.rpos = 0;
            self.rlen = BLOCK;
        }
        self.read_data(buf);
        Poll::Ready(())
    }

    /// Full SD sectors can wait for programming while SDHI holds DAT0 low.
    /// Partial PIO data uses the existing byte accumulator.
    pub fn poll_write_data(&mut self, buf: &[u8]) -> Poll<()> {
        if let Data::Write { lba, left } = self.data
            && self.wpos == 0 && buf.len() == BLOCK {
            let block = buf.try_into().unwrap();
            match self.dev.poll_write(lba, block) {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(Err(())) => { self.status |= ERROR; return Poll::Ready(()); }
                Poll::Ready(Ok(())) => {}
            }
            self.write_done(lba, left);
            return Poll::Ready(());
        }
        self.write_data(buf);
        Poll::Ready(())
    }

    fn write_done(&mut self, lba: u32, left: Option<u32>) {
        let left = left.map(|n| n - 1);
        if left == Some(0) || lba + 1 >= self.dev.blocks() {
            if left != Some(0) { self.status |= OUT_OF_RANGE; }
            self.data = Data::None;
            self.state = State::Tran;
        } else {
            self.data = Data::Write { lba: lba + 1, left };
        }
    }

    fn fill_rbuf(&mut self, lba: u32) {
        let mut b = [0u8; BLOCK];
        if self.dev.read(lba, &mut b).is_err() {
            self.status |= ERROR;
        }
        self.rbuf = b;
        self.rpos = 0;
        self.rlen = BLOCK;
    }

    /// Move `buf.len()` bytes off the data lines. A host reads a block at a
    /// time (or the whole register); bytes past the end read as 0.
    pub fn read_data(&mut self, buf: &mut [u8]) {
        for b in buf.iter_mut() {
            *b = self.read_byte();
        }
    }

    fn read_byte(&mut self) -> u8 {
        match self.data {
            Data::Reg { bytes, len, pos } => {
                let v = bytes[pos];
                if pos + 1 >= len {
                    self.data = Data::None;
                    self.state = State::Tran;
                } else {
                    self.data = Data::Reg { bytes, len, pos: pos + 1 };
                }
                v
            }
            Data::Read { lba, left } => {
                if self.rlen == 0 {
                    self.fill_rbuf(lba);
                }
                let v = self.rbuf[self.rpos];
                self.rpos += 1;
                if self.rpos >= self.rlen {
                    self.rlen = 0;
                    let left = left.map(|n| n - 1);
                    let next = lba + 1;
                    if left == Some(0) {
                        self.data = Data::None;
                        self.state = State::Tran;
                    } else if next >= self.dev.blocks() {
                        // Ran off the end during an open-ended read: the
                        // card flags it and stops sending.
                        self.status |= OUT_OF_RANGE;
                        self.data = Data::None;
                        self.state = State::Tran;
                    } else {
                        self.data = Data::Read { lba: next, left };
                    }
                }
                v
            }
            _ => 0,
        }
    }

    /// Bytes onto the data lines for a CMD24/25 in progress; a block is
    /// programmed when its 512th byte arrives.
    pub fn write_data(&mut self, buf: &[u8]) {
        for &b in buf {
            let Data::Write { lba, left } = self.data else { return };
            self.wbuf[self.wpos] = b;
            self.wpos += 1;
            if self.wpos < BLOCK {
                continue;
            }
            self.wpos = 0;
            let blk = self.wbuf;
            if self.dev.write(lba, &blk).is_err() {
                self.status |= ERROR;
            }
            self.write_done(lba, left);
        }
    }

    /// Give the block device back (the card is being ejected).
    pub fn into_device(self) -> &'static mut dyn BlockDevice {
        self.dev.cancel();
        self.dev
    }
}

/// CRC7 of the register's top 15 bytes, in bits 7:1, end bit 1.
fn with_crc(r: u128) -> u128 {
    let bytes = r.to_be_bytes();
    let mut crc: u8 = 0;
    for &b in &bytes[..15] {
        for i in (0..8).rev() {
            let bit = (b >> i) & 1;
            let top = (crc >> 6) & 1;
            crc = (crc << 1) & 0x7f;
            if bit ^ top != 0 {
                crc ^= 0x09;
            }
        }
    }
    (r & !0xff) | ((crc as u128) << 1) | 1
}

#[cfg(test)]
pub(crate) mod tests {
    extern crate std;
    use super::*;
    use std::boxed::Box;
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::vec::Vec;

    /// RAM-backed sectors the test can still look at after the card owns them.
    pub struct MemDisk {
        pub data: Rc<RefCell<Vec<u8>>>,
        pub ro: bool,
    }
    impl BlockDevice for MemDisk {
        fn blocks(&self) -> u32 {
            (self.data.borrow().len() / BLOCK) as u32
        }
        fn read(&mut self, lba: u32, buf: &mut [u8; BLOCK]) -> Result<(), ()> {
            let o = lba as usize * BLOCK;
            buf.copy_from_slice(self.data.borrow().get(o..o + BLOCK).ok_or(())?);
            Ok(())
        }
        fn write(&mut self, lba: u32, buf: &[u8; BLOCK]) -> Result<(), ()> {
            let o = lba as usize * BLOCK;
            self.data.borrow_mut().get_mut(o..o + BLOCK).ok_or(())?.copy_from_slice(buf);
            Ok(())
        }
        fn read_only(&self) -> bool {
            self.ro
        }
    }

    /// A disk whose sector n is filled with n's low byte, plus a marker.
    pub fn disk(blocks: usize) -> &'static mut MemDisk {
        let mut data = std::vec![0u8; blocks * BLOCK];
        for (n, s) in data.chunks_mut(BLOCK).enumerate() {
            s.fill(n as u8);
            s[0..4].copy_from_slice(&(n as u32).to_le_bytes());
        }
        Box::leak(Box::new(MemDisk { data: Rc::new(RefCell::new(data)), ro: false }))
    }

    fn short(r: Option<Response>) -> u32 {
        match r {
            Some(Response::Short(v)) => v,
            other => panic!("expected a short response, got {other:?}"),
        }
    }

    /// The init sequence Renesas' SD driver runs: CMD0, CMD8, ACMD41
    /// until ready, CMD2, CMD3, CMD9, CMD7.
    pub fn bring_up(c: &mut SdCard) -> u16 {
        assert_eq!(c.command(0, 0), None);
        assert_eq!(short(c.command(8, 0x1aa)), 0x1aa);
        short(c.command(55, 0));
        let ocr = short(c.command(41, 0x40ff_8000));
        assert_ne!(ocr & OCR_BUSY_DONE, 0);
        assert!(matches!(c.command(2, 0), Some(Response::Long(_))));
        let rca = (short(c.command(3, 0)) >> 16) as u16;
        assert!(matches!(c.command(9, (rca as u32) << 16), Some(Response::Long(_))));
        let st = short(c.command(7, (rca as u32) << 16));
        assert_eq!((st >> 9) & 0xf, State::Stby as u32, "R1b reports the state before the command");
        assert_eq!(c.state(), State::Tran);
        rca
    }

    /// G13: a card with VDD off answers nothing; powered again it is in
    /// idle and must be enumerated from CMD0, whatever state it was in.
    #[test]
    fn power_off_silences_the_card_and_power_on_resets_it() {
        let mut c = SdCard::new(disk(2048));
        let rca = bring_up(&mut c);
        c.set_power(false);
        assert!(!c.powered());
        assert_eq!(c.command(8, 0x1aa), None);
        assert_eq!(c.command(13, (rca as u32) << 16), None, "no response at all, not an error");
        c.set_power(true);
        assert_eq!(c.state(), State::Idle);
        assert_eq!(c.command(7, (rca as u32) << 16), None, "the old RCA is gone");
        assert!(bring_up(&mut c) != 0);
        short(c.command(17, 3 * 512));
        let mut b = [0u8; BLOCK];
        c.read_data(&mut b);
        assert_eq!(&b[0..4], &3u32.to_le_bytes(), "the medium survives");
    }

    #[test]
    fn sdsc_card_identifies_and_reads_by_byte_address() {
        let mut c = SdCard::new(disk(2048)); // 1 MiB
        assert!(!c.is_sdhc());
        bring_up(&mut c);
        assert_eq!(c.capacity_blocks(), 2048);
        // CMD17 at byte address 3*512.
        short(c.command(17, 3 * 512));
        assert!(c.data_ready());
        let mut b = [0u8; BLOCK];
        c.read_data(&mut b);
        assert_eq!(&b[0..4], &3u32.to_le_bytes());
        assert_eq!(b[100], 3);
        assert_eq!(c.state(), State::Tran);
        // A misaligned address is an ADDRESS_ERROR, reported in the
        // command's own R1 (type "E R X") and cleared by it; the read never
        // starts.
        let r = short(c.command(17, 3 * 512 + 1));
        assert_ne!(r & ADDRESS_ERROR, 0);
        assert!(!c.data_ready());
        let st = short(c.command(13, (c.rca as u32) << 16));
        assert_eq!(st & ADDRESS_ERROR, 0);
        assert_eq!((st >> 9) & 0xf, State::Tran as u32);
    }

    #[test]
    fn csd_sizes_both_card_types() {
        // CSD 1.0 decoding as a driver does it, for a 1 MiB card.
        let c = SdCard::new(disk(2048));
        let csd = c.csd();
        assert_eq!(csd >> 126, 0);
        let c_size = ((csd >> 62) & 0xfff) as u64;
        let mult = ((csd >> 47) & 7) as u64;
        let bl = ((csd >> 80) & 0xf) as u64;
        assert_eq!((c_size + 1) << (mult + 2) << bl, 1 << 20);
        assert_eq!(csd & 1, 1, "end bit");
        // SDHC: a device claiming 4 GiB, never touched.
        struct Big;
        impl BlockDevice for Big {
            fn blocks(&self) -> u32 {
                8 << 20
            }
            fn read(&mut self, _: u32, _: &mut [u8; BLOCK]) -> Result<(), ()> {
                Ok(())
            }
            fn write(&mut self, _: u32, _: &[u8; BLOCK]) -> Result<(), ()> {
                Ok(())
            }
        }
        let mut c = SdCard::new(Box::leak(Box::new(Big)));
        assert!(c.is_sdhc());
        let csd = c.csd();
        assert_eq!(csd >> 126, 1);
        assert_eq!(((csd >> 48) & 0x3f_ffff) + 1, 8192, "C_SIZE in 512 KiB units");
        // Without HCS the SDHC card never leaves busy.
        c.command(0, 0);
        c.command(8, 0x1aa);
        c.command(55, 0);
        assert_eq!(short(c.command(41, 0x00ff_8000)) & OCR_BUSY_DONE, 0);
        c.command(55, 0);
        assert_eq!(short(c.command(41, 0x40ff_8000)) & (OCR_BUSY_DONE | OCR_CCS), OCR_BUSY_DONE | OCR_CCS);
    }

    #[test]
    fn crc7_matches_the_spec_example() {
        // Simplified spec 4.5: CMD17 arg 0 has CRC7 0x2a over 40 bits;
        // check the polynomial on that frame (0x51 00 00 00 00).
        let mut crc: u8 = 0;
        for &b in &[0x51u8, 0, 0, 0, 0] {
            for i in (0..8).rev() {
                let bit = (b >> i) & 1;
                let top = (crc >> 6) & 1;
                crc = (crc << 1) & 0x7f;
                if bit ^ top != 0 {
                    crc ^= 0x09;
                }
            }
        }
        assert_eq!(crc, 0x2a);
    }

    #[test]
    fn multi_block_write_then_read_back_and_stop() {
        let d = disk(64);
        let data = d.data.clone();
        let mut c = SdCard::new(d);
        let rca = bring_up(&mut c);
        short(c.command(25, 10 * 512));
        assert!(c.wants_data());
        let blk = [0xa5u8; BLOCK];
        c.write_data(&blk);
        c.write_data(&[0x5a; BLOCK]);
        short(c.command(12, 0));
        assert_eq!(c.state(), State::Tran);
        let data = data.borrow();
        assert_eq!(data[10 * 512], 0xa5);
        assert_eq!(data[11 * 512 + 7], 0x5a);
        assert_eq!(data[12 * 512 + 7], 12, "untouched");
        drop(data);
        // ACMD51: the SCR, 8 bytes, then the card is back in tran.
        short(c.command(55, (rca as u32) << 16));
        short(c.command(51, 0));
        let mut scr = [0u8; 8];
        c.read_data(&mut scr);
        assert_eq!(scr[0] & 0xf, 2, "SD_SPEC 2.00");
        assert_eq!(c.state(), State::Tran);
        // Open-ended CMD18 across two blocks.
        short(c.command(18, 10 * 512));
        let mut b = [0u8; BLOCK];
        c.read_data(&mut b);
        assert_eq!(b[9], 0xa5);
        c.read_data(&mut b);
        assert_eq!(b[9], 0x5a);
        short(c.command(12, 0));
        assert!(!c.data_ready());
    }

    #[test]
    fn write_protected_card_refuses_writes() {
        let d = disk(16);
        d.ro = true;
        let mut c = SdCard::new(d);
        let rca = bring_up(&mut c);
        assert_ne!(short(c.command(24, 0)) & WP_VIOLATION, 0);
        assert!(!c.wants_data());
        assert_eq!((short(c.command(13, (rca as u32) << 16)) >> 9) & 0xf, State::Tran as u32);
    }

    #[test]
    fn commands_out_of_state_are_illegal_and_silent() {
        let mut c = SdCard::new(disk(16));
        assert_eq!(c.command(17, 0), None, "a read before identification");
        assert_eq!(c.command(2, 0), None, "CMD2 before ACMD41");
    }
}
