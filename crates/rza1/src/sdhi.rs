//! SDHI, the SD host interface (channel 0 is the IC-7300's SD slot), with
//! its card behind it (`sdcard::SdCard`).
//!
//! Ported from icom-emu hw/rza1/sdhi.c. Why SDHI and not MMCIF: the main
//! image never references MMCIF's base, but passes SDHI0's (0xE804E000)
//! to Renesas' SD driver library (sd_init(port, base, work)). A boot then
//! sets the SD_INFO1/2 masks, releases SOFT_RST, unmasks INFO3/INFO4
//! (card removal/insertion) and polls SD_INFO1.
//!
//! Registers and bits: RZ/A1H hardware manual chapter 50. 16-bit
//! registers at their natural offsets; SD_BUF0 (+0x30) is the 32-bit data
//! port. The driver reads register pairs (SD_RSP00/01, SD_INFO1/2) with
//! one 32-bit load, so a 4-byte access is two halfwords, low first.
//!
//! **No card** is the IC-7300's normal state, and the firmware boots
//! through it: SD_INFO1's INFO5 (card present) reads 0, no insertion
//! event is ever raised, and a command sent anyway ends in a response
//! timeout (SD_INFO2 ERR6, SD_ERR_STS2 bit 0) with INFO0|INFO2 set, which
//! is what an empty slot gives on the real part. `insert` and `eject` model
//! the SD_CD pin later, raising INFO4/INFO3 like a real insertion.
//!
//! Deliberate simplifications, kept from icom-emu: a command, and each
//! block, completes `EVENT_NS` after it is started rather than at the
//! SD clock's rate, and never inside the access that starts it (the
//! driver arms its interrupt wait after writing SD_CMD; completing inside
//! the write raced it). CRC and END errors never happen. SDIO is register
//! storage only.
//!
//! DMA: with CC_EXT_MODE.DMASDRW the DMA request (`dma_request`) replaces
//! the BRE/BWE flags, as the manual says. The firmware reads card registers
//! by PIO and sectors by DMAC channel 7 with SD_BUF0 as one end; the DMAC
//! model moves the block through `buf_read` / `buf_write` (GuestMem
//! reaches only memory, never this port) and then this device's `update`
//! must run so the interrupt lines follow.

use crate::sdcard::{BlockDevice, Response, SdCard};
use hv_core::mmio::{Ctx, Device, Io};

pub const SIZE: u32 = 0x100;
/// How long a command, or a block, takes. icom-emu's figure: short enough
/// that a FAT mount is quick, long enough to be after the access.
pub const EVENT_NS: u64 = 20_000;

const SD_CMD: u32 = 0x00;
const SD_ARG0: u32 = 0x04;
const SD_ARG1: u32 = 0x06;
const SD_STOP: u32 = 0x08;
const SD_SECCNT: u32 = 0x0a;
const SD_RSP00: u32 = 0x0c;
const SD_INFO1: u32 = 0x1c;
const SD_INFO2: u32 = 0x1e;
const SD_INFO1_MASK: u32 = 0x20;
const SD_INFO2_MASK: u32 = 0x22;
const SD_CLK_CTRL: u32 = 0x24;
const SD_SIZE: u32 = 0x26;
const SD_OPTION: u32 = 0x28;
const SD_ERR_STS1: u32 = 0x2c;
const SD_ERR_STS2: u32 = 0x2e;
pub const SD_BUF0: u32 = 0x30;
const SDIO_MODE: u32 = 0x34;
const SDIO_INFO1: u32 = 0x36;
const SDIO_INFO1_MASK: u32 = 0x38;
const CC_EXT_MODE: u32 = 0xd8;
const SOFT_RST: u32 = 0xe0;
const VERSION: u32 = 0xe2;
const EXT_SWAP: u32 = 0xf0;

const CMD_MD3_DATA: u16 = 1 << 11;
const CMD_MD4_READ: u16 = 1 << 12;
const CMD_MD5_MULTI: u16 = 1 << 13;
/// MD6 (and MD7): no automatic CMD12 in extended mode.
const CMD_MD6_NO_CMD12: u16 = 3 << 14;
const CMD_MODE_NO_RESP: u16 = 3;

const STOP_STP: u16 = 1 << 0;
const STOP_SEC: u16 = 1 << 8;

pub const INFO1_RESP_END: u16 = 1 << 0;
pub const INFO1_ACCESS_END: u16 = 1 << 2;
pub const INFO1_REMOVED: u16 = 1 << 3;
pub const INFO1_INSERTED: u16 = 1 << 4;
pub const INFO1_PRESENT: u16 = 1 << 5;
/// SD_WP: 1 = writable. With 0 the firmware never writes.
pub const INFO1_WRITABLE: u16 = 1 << 7;
const INFO1_D3: u16 = 1 << 10;
/// The write-0-to-clear bits.
const INFO1_FLAGS: u16 = 0x031d;
const INFO1_ACCESS: u16 = INFO1_RESP_END | INFO1_ACCESS_END;
const INFO1_CD: u16 = INFO1_REMOVED | INFO1_INSERTED | (1 << 8) | (1 << 9);

const INFO2_ERR4: u16 = 1 << 4;
const INFO2_ERR5: u16 = 1 << 5;
pub const INFO2_RESP_TIMEOUT: u16 = 1 << 6;
const INFO2_DAT0: u16 = 1 << 7;
pub const INFO2_BRE: u16 = 1 << 8;
pub const INFO2_BWE: u16 = 1 << 9;
const INFO2_SCLKDIVEN: u16 = 1 << 13;
const INFO2_CBSY: u16 = 1 << 14;
const INFO2_ILA: u16 = 1 << 15;
const INFO2_FLAGS: u16 = 0x8b7f;

const SOFT_RST_SDRST: u16 = 1 << 0;
const CC_EXT_DMASDRW: u16 = 1 << 1;

/// The three GIC lines, a SoC fact (`map::SDHI0_*_IRQ`).
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Irqs {
    pub card_detect: u32,
    pub access: u32,
    pub sdio: u32,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Phase {
    Idle,
    /// SD_CMD written, response pending.
    Cmd,
    /// A block is (or is about to be) in the buffer.
    Read,
    Write,
    /// Buffer drained; the medium is programming it, CPU still running.
    Program,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Sdhi {
    irqs: Irqs,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    card: Option<SdCard>,
    cmd: u16,
    arg0: u16,
    arg1: u16,
    stop: u16,
    seccnt: u16,
    rsp: [u16; 8],
    info1: u16,
    info2: u16,
    info1_mask: u16,
    info2_mask: u16,
    clk_ctrl: u16,
    size: u16,
    option: u16,
    err_sts1: u16,
    err_sts2: u16,
    sdio_mode: u16,
    sdio_info1: u16,
    sdio_info1_mask: u16,
    cc_ext_mode: u16,
    soft_rst: u16,
    ext_swap: u16,
    phase: Phase,
    multi: bool,
    auto_cmd12: bool,
    /// None: open-ended until SD_STOP.STP.
    blocks_left: Option<u32>,
    buf: [u8; 512],
    buf_pos: usize,
    buf_len: usize,
    event_at: Option<u64>,
    /// What the lines were last driven to, so `update` reports changes
    /// only (None: never driven).
    driven: [Option<bool>; 3],
    pub commands: u64,
    pub blocks: u64,
}

impl Sdhi {
    #[cfg(feature = "snapshot")]
    pub fn snapshot_has_card(&self) -> bool { self.card.is_some() }

    /// An empty slot.
    pub fn new(irqs: Irqs) -> Sdhi {
        let mut s = Sdhi {
            irqs,
            card: None,
            cmd: 0,
            arg0: 0,
            arg1: 0,
            stop: 0,
            seccnt: 0,
            rsp: [0; 8],
            info1: 0,
            info2: 0,
            info1_mask: 0x031d,
            info2_mask: 0x8b7f,
            clk_ctrl: 0x0020,
            size: 0x0200,
            option: 0,
            err_sts1: 0,
            err_sts2: 0,
            sdio_mode: 0,
            sdio_info1: 0,
            sdio_info1_mask: 0xc007,
            cc_ext_mode: 0x1010,
            soft_rst: 0x0006,
            ext_swap: 0,
            phase: Phase::Idle,
            multi: false,
            auto_cmd12: false,
            blocks_left: None,
            buf: [0; 512],
            buf_pos: 0,
            buf_len: 0,
            event_at: None,
            driven: [None; 3],
            commands: 0,
            blocks: 0,
        };
        s.soft_reset();
        s
    }

    /// Put a card in the slot. Card detect sees it (INFO4) once the
    /// controller is out of reset, as the SD_CD pin would.
    pub fn insert(&mut self, dev: &'static mut dyn BlockDevice) {
        self.card = Some(SdCard::new(dev));
        if self.soft_rst & SOFT_RST_SDRST != 0 {
            self.info1 |= INFO1_INSERTED;
        }
    }

    /// Take the card out; a transfer in progress ends.
    pub fn eject(&mut self) -> Option<&'static mut dyn BlockDevice> {
        let c = self.card.take()?;
        if self.soft_rst & SOFT_RST_SDRST != 0 {
            self.info1 |= INFO1_REMOVED;
        }
        if self.phase != Phase::Idle {
            self.finish(false);
        }
        Some(c.into_device())
    }

    pub fn card(&self) -> Option<&SdCard> {
        self.card.as_ref()
    }

    /// The slot's VDD switch (the IC-9700's SDPWS), for the card in it.
    /// A card inserted later keeps its own default, powered: callers that
    /// model the switch re-apply it after `insert`.
    pub fn set_card_power(&mut self, on: bool) {
        if let Some(c) = self.card.as_mut() { c.set_power(on); }
    }

    /// The DMA request to the DMAC: a block buffered (read) or room for
    /// one (write), in DMA mode.
    pub fn dma_request(&self) -> bool {
        self.cc_ext_mode & CC_EXT_DMASDRW != 0
            && matches!(self.phase, Phase::Read | Phase::Write)
            && self.buf_len > 0
            && self.buf_pos < self.buf_len
    }

    /// The DMAC's view of the request: how many 32-bit words it may move
    /// now (the rest of the block), 0 with no request.
    pub fn dma_words(&self) -> u32 {
        if self.dma_request() { (self.buf_len - self.buf_pos).div_ceil(4) as u32 } else { 0 }
    }

    /// Registers with "initial value at reset and when SDRST is 0".
    fn soft_reset(&mut self) {
        self.event_at = None;
        self.phase = Phase::Idle;
        self.stop = 0;
        self.seccnt = 0;
        self.info1 = 0;
        self.info2 = 0;
        self.clk_ctrl &= !(1 << 8); // SCLKEN
        self.option = 0x40ee;
        self.err_sts1 = 0x2000;
        self.err_sts2 = 0;
        self.sdio_info1 = 0;
        self.buf_pos = 0;
        self.buf_len = 0;
    }

    fn schedule(&mut self, now: u64) {
        self.event_at = Some(now + EVENT_NS);
    }

    fn block_size(&self) -> usize {
        match (self.size & 0x3ff) as usize {
            0 => 512,
            n => n.min(512),
        }
    }

    fn finish(&mut self, cmd12: bool) {
        if cmd12
            && let Some(c) = self.card.as_mut() {
            c.command(12, 0);
        }
        self.phase = Phase::Idle;
        self.event_at = None;
        self.info1 |= INFO1_ACCESS_END;
        self.info2 &= !(INFO2_BRE | INFO2_BWE);
    }

    fn run_command(&mut self, now: u64) {
        let idx = (self.cmd & 0x3f) as u8;
        let mode = (self.cmd >> 8) & 7;
        let arg = (self.arg1 as u32) << 16 | self.arg0 as u32;
        self.commands += 1;
        // The driver sends CMD55 itself and the card tracks it; SD_CMD's
        // C1:C0 only tell the controller what kind of command follows.
        let resp = self.card.as_mut().and_then(|c| c.command(idx, arg));
        let want_resp = if mode == 0 { !matches!(idx, 0 | 4 | 15) } else { mode != CMD_MODE_NO_RESP };

        if want_resp && resp.is_none() {
            self.info2 |= INFO2_RESP_TIMEOUT;
            self.err_sts2 |= 1;
            self.info1 |= INFO1_RESP_END | INFO1_ACCESS_END;
            self.phase = Phase::Idle;
            return;
        }
        self.rsp = [0; 8];
        match resp {
            Some(Response::Short(r)) => {
                self.rsp[0] = r as u16;
                self.rsp[1] = (r >> 16) as u16;
            }
            Some(Response::Long(r)) => {
                // SD_RSP00..07 hold bits [127:8]: the CRC byte dropped.
                for k in 0..8 {
                    self.rsp[k] = (r >> (8 + 16 * k)) as u16;
                }
                self.rsp[7] &= 0xff;
            }
            None => {}
        }

        let card_reads = self.card.as_ref().is_some_and(|c| c.data_ready());
        let card_writes = self.card.as_ref().is_some_and(|c| c.wants_data());
        let data = if mode == 0 {
            self.multi = idx == 18 || idx == 25;
            self.auto_cmd12 = self.multi && self.stop & STOP_SEC != 0;
            if card_reads {
                Phase::Read
            } else if card_writes {
                Phase::Write
            } else {
                Phase::Idle
            }
        } else if self.cmd & CMD_MD3_DATA != 0 {
            self.multi = self.cmd & CMD_MD5_MULTI != 0;
            self.auto_cmd12 = self.multi && self.cmd & CMD_MD6_NO_CMD12 == 0 && self.stop & STOP_SEC != 0;
            if self.cmd & CMD_MD4_READ != 0 { Phase::Read } else { Phase::Write }
        } else {
            Phase::Idle
        };

        self.info1 |= INFO1_RESP_END;
        if data == Phase::Idle {
            self.phase = Phase::Idle;
            return;
        }
        self.blocks_left = if !self.multi {
            Some(1)
        } else if self.stop & STOP_SEC != 0 {
            Some(if self.seccnt != 0 { self.seccnt as u32 } else { 0x10000 })
        } else {
            None
        };
        self.phase = data;
        self.buf_pos = 0;
        self.buf_len = 0;
        self.schedule(now); // first block ready / buffer free
    }

    fn event(&mut self, now: u64) {
        self.event_at = None;
        match self.phase {
            Phase::Cmd => self.run_command(now),
            Phase::Read => {
                let n = self.block_size();
                match self.card.as_mut() {
                    Some(c) => {
                        if c.poll_read_data(&mut self.buf[..n]).is_pending() {
                            self.schedule(now);
                            return;
                        }
                    },
                    None => self.buf[..n].fill(0),
                }
                self.buf_len = n;
                self.buf_pos = 0;
                if self.medium_error() { return; }
                if self.cc_ext_mode & CC_EXT_DMASDRW == 0 {
                    self.info2 |= INFO2_BRE;
                }
            }
            Phase::Write => {
                self.buf_len = self.block_size();
                self.buf_pos = 0;
                if self.cc_ext_mode & CC_EXT_DMASDRW == 0 {
                    self.info2 |= INFO2_BWE;
                }
            }
            Phase::Program => self.program(now),
            Phase::Idle => {}
        }
    }

    fn program(&mut self, now: u64) {
        let n = self.buf_len;
        if self.card.as_mut().is_some_and(|c| c.poll_write_data(&self.buf[..n]).is_pending()) {
            self.phase = Phase::Program;
            self.schedule(now);
            return;
        }
        if self.medium_error() { return; }
        self.phase = Phase::Write;
        self.block_done(now);
    }

    fn medium_error(&mut self) -> bool {
        if !self.card.as_ref().is_some_and(SdCard::data_error) { return false; }
        // ERR4 is the data timeout. Never offer failed reads to DMA or signal
        // an acknowledged write after the backing medium refused it.
        self.info2 |= INFO2_ERR4;
        self.buf_len = 0;
        self.finish(false);
        true
    }

    fn block_done(&mut self, now: u64) {
        self.blocks += 1;
        if let Some(n) = self.blocks_left.as_mut() {
            *n -= 1;
            if *n == 0 {
                let c12 = self.auto_cmd12;
                self.finish(c12);
                return;
            }
        }
        // The DMA request drops between blocks (buf_len 0): icom-emu's DMAC
        // moves a block per rising edge, and a request held high from one
        // block into the next stalled the IC-9700's multi-block reads.
        self.buf_len = 0;
        self.buf_pos = 0;
        self.schedule(now);
    }

    /// The SD_BUF0 data port, as the CPU or the DMAC reads it: `size`
    /// bytes, little-endian. `now` times the next block.
    pub fn buf_read(&mut self, now: u64, size: u8) -> u32 {
        if self.phase != Phase::Read || self.buf_pos >= self.buf_len {
            self.info2 |= INFO2_ERR5;
            return 0;
        }
        let mut v = 0u32;
        for i in 0..size as usize {
            if self.buf_pos >= self.buf_len {
                break;
            }
            v |= (self.buf[self.buf_pos] as u32) << (8 * i);
            self.buf_pos += 1;
        }
        if self.buf_pos >= self.buf_len {
            self.info2 &= !INFO2_BRE;
            self.block_done(now);
        }
        v
    }

    pub fn buf_write(&mut self, now: u64, size: u8, value: u32) {
        if self.phase != Phase::Write || self.buf_len == 0 || self.buf_pos >= self.buf_len {
            self.info2 |= INFO2_ERR4;
            return;
        }
        for i in 0..size as usize {
            if self.buf_pos >= self.buf_len {
                break;
            }
            self.buf[self.buf_pos] = (value >> (8 * i)) as u8;
            self.buf_pos += 1;
        }
        if self.buf_pos >= self.buf_len {
            self.info2 &= !INFO2_BWE;
            self.program(now);
        }
    }

    fn read16(&mut self, now: u64, off: u32) -> u16 {
        if (SD_RSP00..SD_INFO1).contains(&off) {
            return self.rsp[((off - SD_RSP00) / 2) as usize];
        }
        let inserted = self.card.is_some();
        match off {
            SD_CMD => self.cmd,
            SD_ARG0 => self.arg0,
            SD_ARG1 => self.arg1,
            SD_STOP => self.stop,
            SD_SECCNT => self.seccnt,
            SD_INFO1 => {
                let ro = self.card.as_ref().is_some_and(|c| c.read_only());
                (self.info1 & INFO1_FLAGS)
                    | if inserted { INFO1_PRESENT | INFO1_D3 } else { 0 }
                    | if inserted && !ro { INFO1_WRITABLE } else { 0 }
            }
            SD_INFO2 => {
                (self.info2 & INFO2_FLAGS)
                    | if self.phase == Phase::Program { 0 } else { INFO2_DAT0 }
                    | if self.phase == Phase::Idle { INFO2_SCLKDIVEN } else { INFO2_CBSY }
            }
            SD_INFO1_MASK => self.info1_mask,
            SD_INFO2_MASK => self.info2_mask,
            SD_CLK_CTRL => self.clk_ctrl,
            SD_SIZE => self.size,
            SD_OPTION => self.option,
            SD_ERR_STS1 => self.err_sts1,
            SD_ERR_STS2 => self.err_sts2,
            SD_BUF0 | 0x32 => self.buf_read(now, 2) as u16,
            SDIO_MODE => self.sdio_mode,
            SDIO_INFO1 => self.sdio_info1,
            SDIO_INFO1_MASK => self.sdio_info1_mask,
            CC_EXT_MODE => self.cc_ext_mode,
            SOFT_RST => self.soft_rst,
            VERSION => 0x820b,
            EXT_SWAP => self.ext_swap,
            _ => 0,
        }
    }

    fn write16(&mut self, now: u64, off: u32, v: u16) {
        match off {
            SD_CMD => {
                if self.phase != Phase::Idle {
                    self.info2 |= INFO2_ILA;
                    return;
                }
                self.cmd = v;
                self.err_sts1 = 0x2000;
                self.err_sts2 = 0;
                self.phase = Phase::Cmd;
                self.schedule(now);
            }
            SD_ARG0 => self.arg0 = v,
            SD_ARG1 => self.arg1 = v,
            SD_STOP => {
                self.stop = v & (STOP_SEC | STOP_STP);
                if v & STOP_STP != 0 && (matches!(self.phase, Phase::Read | Phase::Write | Phase::Program)
                    || self.card.as_ref().is_some_and(|c| c.data_ready() || c.wants_data())) {
                    // After a medium error the controller is idle but an open
                    // CMD18/25 can still be active at the card. STP cancels it.
                    let stop_card = self.multi || self.card.as_ref().is_some_and(|c| c.data_ready() || c.wants_data());
                    self.finish(stop_card);
                }
            }
            SD_SECCNT => self.seccnt = v,
            SD_INFO1 => self.info1 &= v | !INFO1_FLAGS,
            SD_INFO2 => self.info2 &= v | !INFO2_FLAGS,
            SD_INFO1_MASK => self.info1_mask = v & INFO1_FLAGS,
            SD_INFO2_MASK => self.info2_mask = v & INFO2_FLAGS,
            SD_CLK_CTRL => self.clk_ctrl = v & 0x3ff,
            SD_SIZE => self.size = v & 0x3ff,
            SD_OPTION => self.option = (v & 0x80ff) | 0x4000,
            SD_BUF0 | 0x32 => self.buf_write(now, 2, v as u32),
            SDIO_MODE => self.sdio_mode = v & 0x0305,
            SDIO_INFO1 => self.sdio_info1 &= v | !0xc001,
            SDIO_INFO1_MASK => self.sdio_info1_mask = v & 0xc007,
            CC_EXT_MODE => self.cc_ext_mode = (v & CC_EXT_DMASDRW) | 0x1010,
            SOFT_RST => {
                if v & SOFT_RST_SDRST == 0 {
                    self.soft_reset();
                } else if self.soft_rst & SOFT_RST_SDRST == 0 && self.card.is_some() {
                    // Leaving reset, card detect sees a card already there.
                    self.info1 |= INFO1_INSERTED;
                }
                self.soft_rst = (v & SOFT_RST_SDRST) | 0x0006;
            }
            EXT_SWAP => self.ext_swap = v & 0x1900,
            _ => {}
        }
    }

    fn lines(&self) -> [bool; 3] {
        let i1 = self.info1 & !self.info1_mask;
        [
            i1 & INFO1_CD != 0,
            i1 & INFO1_ACCESS != 0 || self.info2 & !self.info2_mask & INFO2_FLAGS != 0,
            self.sdio_info1 & !self.sdio_info1_mask & 0xc001 != 0,
        ]
    }
}

impl Device for Sdhi {
    fn name(&self) -> &'static str {
        "sdhi"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        // The data port takes a whole word as one access; anything else
        // is halfwords, low first, as the bus splits it on the real part.
        if offset == SD_BUF0 && size == 4 {
            return self.buf_read(ctx.now_ns, 4);
        }
        let base = offset & !1;
        let mut v = 0u32;
        let mut o = base;
        while o < offset + size as u32 {
            v |= (self.read16(ctx.now_ns, o) as u32) << (8 * (o - base));
            o += 2;
        }
        (v >> (8 * (offset - base))) & if size == 4 { u32::MAX } else { (1 << (8 * size as u32)) - 1 }
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        if offset == SD_BUF0 && size == 4 {
            return self.buf_write(ctx.now_ns, 4, value);
        }
        if size == 1 {
            // A byte store merges into its halfword (none of the firmware's
            // stores are bytes, but a merged store is what the bus does).
            let base = offset & !1;
            let sh = 8 * (offset - base);
            let old = self.read16(ctx.now_ns, base) as u32;
            let v = (old & !(0xff << sh)) | ((value & 0xff) << sh);
            return self.write16(ctx.now_ns, base, v as u16);
        }
        self.write16(ctx.now_ns, offset, value as u16);
        if size == 4 {
            self.write16(ctx.now_ns, offset + 2, (value >> 16) as u16);
        }
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        while let Some(t) = self.event_at {
            if t > ctx.now_ns {
                break;
            }
            self.event(t);
        }
        let ids = [self.irqs.card_detect, self.irqs.access, self.irqs.sdio];
        for (i, level) in self.lines().into_iter().enumerate() {
            if self.driven[i] != Some(level) {
                self.driven[i] = Some(level);
                io.irq.set_level(ids[i], level);
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.event_at
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::sdcard::tests::disk;
    use hv_core::mmio::testkit::{Irqs as Rec, Ram};

    const IRQS: Irqs = Irqs { card_detect: 302, access: 303, sdio: 304 };

    struct Rig {
        s: Sdhi,
        irq: Rec,
        ram: Ram,
        now: u64,
    }

    impl Rig {
        fn new(s: Sdhi) -> Rig {
            Rig { s, irq: Rec::default(), ram: Ram::new(0x2000_0000, 16), now: 0 }
        }
        fn ctx(&self) -> Ctx {
            Ctx { now_ns: self.now }
        }
        fn upd(&mut self) {
            let c = self.ctx();
            self.s.update(&c, &mut Io { irq: &mut self.irq, mem: &mut self.ram });
        }
        fn rd(&mut self, off: u32, size: u8) -> u32 {
            let c = self.ctx();
            let v = self.s.read(&c, off, size);
            self.upd();
            v
        }
        fn wr(&mut self, off: u32, size: u8, v: u32) {
            let c = self.ctx();
            self.s.write(&c, off, size, v);
            self.upd();
        }
        /// Let guest time pass to the next event, as the hypervisor does.
        fn run(&mut self) {
            while let Some(t) = self.s.next_event_ns() {
                self.now = t;
                self.upd();
            }
        }
        /// The driver's bring-up: masks, SOFT_RST released, card-detect
        /// interrupts (INFO3/INFO4) unmasked.
        fn driver_init(&mut self) {
            self.wr(SOFT_RST, 2, 0);
            self.wr(SOFT_RST, 2, 1);
            self.wr(SD_INFO1_MASK, 2, 0x031d & !(INFO1_REMOVED | INFO1_INSERTED) as u32);
            self.wr(SD_INFO2_MASK, 2, 0x8b7f);
        }
        /// Issue a command and wait as the driver does: poll SD_INFO1 and
        /// SD_INFO2 (one 32-bit read) for response end or an error.
        fn cmd(&mut self, cmd: u16, arg: u32) -> (u32, u16) {
            self.wr(SD_INFO1, 2, !(INFO1_RESP_END | INFO1_ACCESS_END) as u32 & 0xffff);
            self.wr(SD_INFO2, 2, 0);
            self.wr(SD_ARG0, 4, arg); // ARG0 and ARG1 in one store
            self.wr(SD_CMD, 2, cmd as u32);
            let v = self.rd(SD_INFO1, 4);
            assert_eq!(v & INFO1_RESP_END as u32, 0, "never inside the write");
            self.now += EVENT_NS;
            self.upd();
            let v = self.rd(SD_INFO1, 4);
            assert_ne!(v & (INFO1_RESP_END as u32 | (INFO2_RESP_TIMEOUT as u32) << 16), 0);
            (self.rd(SD_RSP00, 4), (v >> 16) as u16)
        }
    }

    #[test]
    fn empty_slot_reads_absent_and_commands_time_out() {
        let mut r = Rig::new(Sdhi::new(IRQS));
        r.driver_init();
        r.run();
        let i1 = r.rd(SD_INFO1, 2) as u16;
        assert_eq!(i1 & (INFO1_PRESENT | INFO1_INSERTED | INFO1_WRITABLE), 0);
        assert!(!r.irq.high(302), "no card-detect interrupt for an empty slot");
        assert_eq!(r.rd(VERSION, 2), 0x820b);
        // A command anyway (CMD0 has no response; CMD8 wants one).
        r.wr(SD_INFO2_MASK, 2, 0x8b7f & !INFO2_RESP_TIMEOUT as u32);
        let (_, i2) = r.cmd(0x0408, 0x1aa);
        assert_ne!(i2 & INFO2_RESP_TIMEOUT, 0);
        assert_eq!(r.rd(SD_ERR_STS2, 2) & 1, 1);
        assert!(r.irq.high(303), "the unmasked timeout raises the access line");
        r.wr(SD_INFO2, 2, !INFO2_RESP_TIMEOUT as u32 & 0xffff);
        assert!(!r.irq.high(303));
        assert_ne!(r.rd(SD_INFO2, 2) as u16 & INFO2_SCLKDIVEN, 0, "bus free");
    }

    #[test]
    fn card_present_at_reset_release_raises_insertion() {
        let mut s = Sdhi::new(IRQS);
        s.insert(disk(64));
        let mut r = Rig::new(s);
        r.driver_init();
        let i1 = r.rd(SD_INFO1, 2) as u16;
        assert_ne!(i1 & INFO1_INSERTED, 0);
        assert_ne!(i1 & INFO1_PRESENT, 0);
        assert_ne!(i1 & INFO1_WRITABLE, 0);
        assert!(r.irq.high(302));
        r.wr(SD_INFO1, 2, !INFO1_INSERTED as u32 & 0xffff);
        assert!(!r.irq.high(302));
        // Eject while running: removal.
        assert!(r.s.eject().is_some());
        r.upd();
        assert!(r.irq.high(302));
        assert_eq!(r.rd(SD_INFO1, 2) as u16 & INFO1_PRESENT, 0);
    }

    fn identify(r: &mut Rig) -> u32 {
        r.cmd(0x0000, 0);
        let (v, _) = r.cmd(0x0408, 0x1aa);
        assert_eq!(v, 0x1aa);
        r.cmd(0x0037, 0);
        let (ocr, _) = r.cmd(0x0769, 0x40ff_8000); // ACMD41, R3
        assert_ne!(ocr & 0x8000_0000, 0);
        r.cmd(0x0002, 0);
        // R2: SD_RSP06/07 hold CID bits [127:96]; MID is bits 127:120,
        // which lands in the low byte of SD_RSP07.
        assert_eq!(r.rd(SD_RSP00 + 14, 2), 0x1b);
        let (r6, _) = r.cmd(0x0003, 0);
        let rca = r6 & 0xffff_0000;
        r.cmd(0x0009, rca);
        r.cmd(0x0007, rca);
        rca
    }

    #[test]
    fn pio_card_register_and_sector_reads() {
        let mut s = Sdhi::new(IRQS);
        s.insert(disk(64));
        let mut r = Rig::new(s);
        r.driver_init();
        let rca = identify(&mut r);
        // ACMD51 (SCR, 8 bytes) by PIO: SD_SIZE 8, then BRE, then SD_BUF0.
        r.cmd(0x0037, rca);
        r.wr(SD_SIZE, 2, 8);
        r.cmd(0x0073, 0);
        r.run();
        assert_ne!(r.rd(SD_INFO2, 2) as u16 & INFO2_BRE, 0);
        let w0 = r.rd(SD_BUF0, 4);
        assert_eq!(w0 & 0xf, 2, "SCR byte 0: SD_SPEC 2.00");
        r.rd(SD_BUF0, 4);
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
        // CMD17 of sector 5 by PIO.
        r.wr(SD_SIZE, 2, 512);
        r.cmd(0x0011, 5 * 512);
        r.run();
        let mut got = std::vec::Vec::new();
        for _ in 0..128 {
            got.extend_from_slice(&r.rd(SD_BUF0, 4).to_le_bytes());
        }
        assert_eq!(&got[0..4], &5u32.to_le_bytes());
        assert_eq!(got[511], 5);
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
        // Reading past the end of the data is an ERR5, not a hang.
        r.rd(SD_BUF0, 4);
        assert_ne!(r.rd(SD_INFO2, 2) as u16 & INFO2_ERR5, 0);
    }

    #[test]
    fn dma_multi_block_read_with_auto_cmd12() {
        let mut s = Sdhi::new(IRQS);
        s.insert(disk(64));
        let mut r = Rig::new(s);
        r.driver_init();
        identify(&mut r);
        r.wr(CC_EXT_MODE, 2, CC_EXT_DMASDRW as u32);
        r.wr(SD_STOP, 2, STOP_SEC as u32);
        r.wr(SD_SECCNT, 2, 3);
        r.cmd(0x0012, 7 * 512); // CMD18
        let mut blocks = std::vec::Vec::new();
        for _ in 0..3 {
            assert!(!r.s.dma_request(), "the request rises only once a block is buffered");
            r.now = r.s.next_event_ns().unwrap();
            r.upd();
            assert!(r.s.dma_request());
            assert_eq!(r.rd(SD_INFO2, 2) as u16 & INFO2_BRE, 0, "DMA mode: no BRE");
            // The DMAC moves the block.
            let mut b = [0u8; 512];
            for w in b.chunks_mut(4) {
                w.copy_from_slice(&r.s.buf_read(r.now, 4).to_le_bytes());
            }
            r.upd();
            blocks.push(b);
        }
        assert_eq!(blocks[0][4], 7);
        assert_eq!(blocks[2][4], 9);
        assert!(!r.s.dma_request());
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
        assert_eq!(r.s.card().unwrap().state(), crate::sdcard::State::Tran, "auto CMD12 sent");
    }

    #[test]
    fn pio_write_reaches_the_medium() {
        let d = disk(64);
        let data = d.data.clone();
        let mut s = Sdhi::new(IRQS);
        s.insert(d);
        let mut r = Rig::new(s);
        r.driver_init();
        identify(&mut r);
        r.cmd(0x0018, 2 * 512); // CMD24
        r.run();
        assert_ne!(r.rd(SD_INFO2, 2) as u16 & INFO2_BWE, 0);
        for i in 0..128u32 {
            r.wr(SD_BUF0, 4, 0x0101_0101 * (i & 0xff));
        }
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
        assert_eq!(data.borrow()[2 * 512 + 4 * 3], 3);
    }
    #[test]
    fn medium_failures_raise_data_timeout_and_do_not_feed_dma() {
        struct Failed;
        impl BlockDevice for Failed {
            fn blocks(&self) -> u32 { 65536 }
            fn read(&mut self, _: u32, _: &mut [u8; 512]) -> Result<(), ()> { Err(()) }
            fn write(&mut self, _: u32, _: &[u8; 512]) -> Result<(), ()> { Err(()) }
        }
        for write in [false, true] {
            let mut s = Sdhi::new(IRQS);
            s.insert(std::boxed::Box::leak(std::boxed::Box::new(Failed)));
            let mut r = Rig::new(s);
            r.driver_init(); identify(&mut r);
            r.wr(CC_EXT_MODE, 2, CC_EXT_DMASDRW as u32);
            r.wr(SD_INFO2_MASK, 2, 0x8b7f & !INFO2_ERR4 as u32);
            r.cmd(if write {25} else {18}, 512);
            r.run();
            if write {
                assert!(r.s.dma_request());
                for _ in 0..128 { r.s.buf_write(r.now, 4, 0x12345678); }
                r.upd();
            }
            assert!(!r.s.dma_request());
            assert_ne!(r.rd(SD_INFO2, 2) as u16 & INFO2_ERR4, 0);
            assert!(r.irq.high(303));
            // The card retains the failure until the driver's status read.
            let rca = 0x4567_0000;
            assert_ne!(r.cmd(13, rca).0 & (1 << 19), 0);
            r.wr(SD_STOP, 2, STOP_STP as u32);
            assert_eq!(r.s.card().unwrap().state(), crate::sdcard::State::Tran);
        }
    }

    #[test]
    fn slow_medium_keeps_cpu_running_and_waits_for_each_dma_block() {
        use std::sync::{Arc, atomic::{AtomicBool, Ordering}};
        struct Slow { ready: Arc<AtomicBool>, data: [[u8; 512]; 2] }
        impl BlockDevice for Slow {
            fn blocks(&self) -> u32 { 65536 }
            fn read(&mut self, _: u32, _: &mut [u8; 512]) -> Result<(), ()> { panic!("blocking read") }
            fn write(&mut self, _: u32, _: &[u8; 512]) -> Result<(), ()> { panic!("blocking write") }
            fn poll_read(&mut self, lba: u32, b: &mut [u8; 512]) -> core::task::Poll<Result<(), ()>> {
                if !self.ready.load(Ordering::Acquire) { return core::task::Poll::Pending; }
                *b = self.data[lba as usize]; core::task::Poll::Ready(Ok(()))
            }
            fn poll_write(&mut self, lba: u32, b: &[u8; 512]) -> core::task::Poll<Result<(), ()>> {
                if !self.ready.load(Ordering::Acquire) { return core::task::Poll::Pending; }
                self.data[lba as usize] = *b; core::task::Poll::Ready(Ok(()))
            }
        }
        let ready = Arc::new(AtomicBool::new(false));
        let d = std::boxed::Box::leak(std::boxed::Box::new(Slow { ready: ready.clone(), data: [[0;512];2] }));
        let mut s = Sdhi::new(IRQS); s.insert(d);
        let mut r = Rig::new(s); r.driver_init(); identify(&mut r);
        r.wr(CC_EXT_MODE, 2, CC_EXT_DMASDRW as u32);
        r.wr(SD_STOP, 2, STOP_SEC as u32); r.wr(SD_SECCNT, 2, 2);
        r.cmd(25, 0);
        for block in 0..2u32 {
            r.now += EVENT_NS; r.upd(); assert!(r.s.dma_request());
            ready.store(false, Ordering::Release);
            for _ in 0..128 { r.s.buf_write(r.now, 4, 0x22222222 + block*0x11111111); }
            for _ in 0..50 {
                r.now += EVENT_NS; r.upd(); // returns every time; CPU may run between polls
                assert!(!r.s.dma_request());
                assert_eq!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
                assert_eq!(r.rd(SD_INFO2, 2) as u16 & INFO2_DAT0, 0);
            }
            ready.store(true, Ordering::Release); r.now += EVENT_NS; r.upd();
        }
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
        assert_eq!(r.s.card().unwrap().state(), crate::sdcard::State::Tran);
        ready.store(false, Ordering::Release); r.cmd(18, 0);
        for block in 0..2u32 {
            ready.store(false, Ordering::Release);
            for _ in 0..50 {
                r.now += EVENT_NS; r.upd(); assert!(!r.s.dma_request());
                assert_eq!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
            }
            ready.store(true, Ordering::Release); r.now += EVENT_NS; r.upd();
            assert!(r.s.dma_request());
            for _ in 0..128 { assert_eq!(r.s.buf_read(r.now, 4), 0x22222222 + block*0x11111111); }
        }
        assert_ne!(r.rd(SD_INFO1, 2) as u16 & INFO1_ACCESS_END, 0);
    }

}
