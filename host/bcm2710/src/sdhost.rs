//! The SD card, through the SDHOST controller with programmed I/O: what the
//! picker and a running radio need to read the store and save a radio's
//! EEPROM (crates/cardstore).
//!
//! Ported from zboot's loader driver (the sibling kernel's card and
//! speed-selection code, same owner), which reads
//! this very card on every power-on. Programmed I/O, no DMA or interrupts:
//! the transfers are a few megabytes when a radio starts and 16 KB when it
//! saves, and the cores that make them have nothing better to do (the
//! picker) or must not be held for long anyway (a save is spread over
//! housekeeping ticks by its caller, not hurried by DMA).
//!
//! The decisions zboot's driver records, kept here:
//! - The data clock is divided from the highest of the core clock's
//!   reported, measured and maximum rates: the first board's firmware
//!   reported 250 MHz while the core ran at 400, which overclocked the
//!   card and failed every transfer.
//! - SLOW_CARD stays set in SDHCFG, turning off the controller's own clock
//!   switching; without it, one transfer completed and every command after
//!   failed with CRC and timeout errors no reset cleared.
//! - High Speed (50 MHz) is asked for, and a card that refuses it, or a
//!   transfer that fails at it, drops back to 25 MHz once.

use super::{PERIPH, rd, wr};

const BASE: usize = PERIPH + 0x20_2000;
const SDCMD: usize = BASE;
const SDARG: usize = BASE + 0x04;
const SDTOUT: usize = BASE + 0x08;
const SDCDIV: usize = BASE + 0x0c;
const SDRSP0: usize = BASE + 0x10;
const SDHSTS: usize = BASE + 0x20;
const SDVDD: usize = BASE + 0x30;
const SDEDM: usize = BASE + 0x34;
const SDHCFG: usize = BASE + 0x38;
const SDHBCT: usize = BASE + 0x3c;
const SDDATA: usize = BASE + 0x40;
const SDHBLC: usize = BASE + 0x50;

const CMD_NEW: u32 = 0x8000;
const CMD_FAIL: u32 = 0x4000;
const CMD_BUSYWAIT: u32 = 0x800;
const CMD_NO_RESPONSE: u32 = 0x400;
const CMD_LONG_RESPONSE: u32 = 0x200;
const CMD_WRITE: u32 = 0x80;
const CMD_READ: u32 = 0x40;

const HSTS_ERRORS: u32 = 0xf8;
const HSTS_CLEAR: u32 = 0x7f8;
const HCFG_SLOW_CARD: u32 = 1 << 3;
const HCFG_WIDE_EXT_BUS: u32 = 1 << 2;
const HCFG_WIDE_INT_BUS: u32 = 1 << 1;
const FSM_MASK: u32 = 0xf;
const FSM_DATAMODE: u32 = 1;
const FIFO_WORDS: u32 = 16;

const GPFSEL: usize = PERIPH + 0x20_0000;
const GPPUD: usize = PERIPH + 0x20_0094;
const GPPUDCLK1: usize = PERIPH + 0x20_009c;

pub const SECTOR: usize = 512;

#[derive(Clone, Copy, PartialEq)]
enum Resp {
    None,
    R1,
    R1b,
    R2,
    R3,
}

fn micros() -> u64 {
    #[cfg(target_arch = "aarch64")]
    {
        let (c, f) = (hv_core::arch::cntpct_el0(), hv_core::arch::cntfrq_el0());
        (c as u128 * 1_000_000 / f.max(1) as u128) as u64
    }
    #[cfg(not(target_arch = "aarch64"))]
    0
}

fn delay_us(us: u64) {
    let end = micros() + us;
    while micros() < end {
        core::hint::spin_loop();
    }
}

/// GPIO 48-53 to the SDHOST (ALT0), pulls up on the command and data
/// lines, as zboot leaves them; set again in case anything changed them.
fn pins() {
    for pin in 48..54usize {
        let reg = GPFSEL + (pin / 10) * 4;
        let shift = (pin % 10) * 3;
        wr(reg, (rd(reg) & !(7 << shift)) | (4 << shift));
    }
    // The BCM2835 sequence the RP3A0 still uses: GPPUD, then clock it
    // into the chosen pins.
    wr(GPPUD, 2);
    delay_us(1);
    wr(GPPUDCLK1, 0b11_1110 << 16);
    delay_us(1);
    wr(GPPUD, 0);
    wr(GPPUDCLK1, 0);
}

fn issue(index: u32, arg: u32, resp: Resp, extra: u32) -> Result<(), &'static str> {
    let deadline = micros() + 500_000;
    while rd(SDCMD) & CMD_NEW != 0 {
        if micros() > deadline {
            return Err("sd: controller stuck");
        }
    }
    wr(SDHSTS, HSTS_CLEAR);
    wr(SDARG, arg);
    let flags = match resp {
        Resp::None => CMD_NO_RESPONSE,
        Resp::R2 => CMD_LONG_RESPONSE,
        Resp::R1b => CMD_BUSYWAIT,
        _ => 0,
    };
    wr(SDCMD, index | flags | extra | CMD_NEW);
    Ok(())
}

fn finish() -> Result<u32, &'static str> {
    let deadline = micros() + 1_000_000;
    loop {
        let c = rd(SDCMD);
        if c & CMD_NEW == 0 {
            if c & CMD_FAIL != 0 || rd(SDHSTS) & HSTS_ERRORS != 0 {
                return Err("sd: command failed");
            }
            return Ok(rd(SDRSP0));
        }
        if micros() > deadline {
            return Err("sd: command timed out");
        }
    }
}

fn cmd(index: u32, arg: u32, resp: Resp, extra: u32) -> Result<u32, &'static str> {
    issue(index, arg, resp, extra)?;
    finish()
}

/// SDCDIV for `hz` from a `core` clock: SD clock = core / (div + 2),
/// rounded so the card is never clocked above `hz`.
fn divider(core: u32, hz: u32) -> u32 {
    let div = (core / hz).saturating_sub(2);
    let div = if core / (div + 2) > hz { div + 1 } else { div };
    div.min(0x7ff)
}

fn set_clock(core: u32, hz: u32) {
    wr(SDCDIV, divider(core, hz));
}

fn reset_controller() {
    wr(SDVDD, 0);
    wr(SDCMD, 0);
    wr(SDARG, 0);
    wr(SDTOUT, 0x00f0_0000);
    wr(SDCDIV, 0);
    wr(SDHSTS, HSTS_CLEAR);
    wr(SDHCFG, 0);
    wr(SDHBCT, 0);
    wr(SDHBLC, 0);
    // FIFO thresholds as Linux sets them.
    let edm = rd(SDEDM) & !((0x1f << 14) | (0x1f << 9));
    wr(SDEDM, edm | (4 << 14) | (4 << 9));
    delay_us(20_000);
    wr(SDVDD, 1);
    delay_us(20_000);
    wr(SDHCFG, HCFG_SLOW_CARD | HCFG_WIDE_INT_BUS);
}

fn wait_fifo(want_space: bool) -> Result<u32, &'static str> {
    let deadline = micros() + 500_000;
    loop {
        let fill = (rd(SDEDM) >> 4) & 0x1f;
        let n = if want_space { FIFO_WORDS - fill } else { fill };
        if n > 0 {
            return Ok(n);
        }
        if rd(SDHSTS) & HSTS_ERRORS != 0 {
            return Err("sd: data error");
        }
        if micros() > deadline {
            return Err("sd: data timed out");
        }
    }
}

fn wait_idle() -> Result<(), &'static str> {
    let deadline = micros() + 1_000_000;
    while rd(SDEDM) & FSM_MASK != FSM_DATAMODE {
        if micros() > deadline {
            return Err("sd: transfer did not finish");
        }
    }
    if rd(SDHSTS) & HSTS_ERRORS != 0 { Err("sd: data error") } else { Ok(()) }
}

/// The CMD6 switch-function status (64 bytes).
fn switch_status(argument: u32, out: &mut [u8; 64]) -> Result<(), &'static str> {
    wr(SDHBCT, 64);
    wr(SDHBLC, 1);
    issue(6, argument, Resp::R1, CMD_READ)?;
    let mut i = 0;
    while i < out.len() {
        let n = wait_fifo(false)?;
        for _ in 0..n.min(((out.len() - i) / 4) as u32) {
            out[i..i + 4].copy_from_slice(&rd(SDDATA).to_le_bytes());
            i += 4;
        }
    }
    if finish()? & 0xfff9_a008 != 0 {
        return Err("sd: switch R1 error");
    }
    wait_idle()?;
    delay_us(1);
    Ok(())
}

/// SD Physical Layer Simplified Specification 4.3.10-11: 3.3 V High
/// Speed, function group 1, function 1.
fn high_speed(core: u32) -> Result<bool, &'static str> {
    set_clock(core, 25_000_000);
    let mut b = [0; 64];
    switch_status(0x00ff_fff1, &mut b)?;
    if b[13] & 2 == 0 {
        return Ok(false);
    }
    if b[17] > 1 || b[17] == 1 && b[29] & 2 != 0 {
        return Err("sd: high speed busy or unknown status");
    }
    switch_status(0x80ff_fff1, &mut b)?;
    if b[13] & 2 == 0 || b[16] & 15 != 1 || b[17] > 1 || b[17] == 1 && b[29] & 2 != 0 {
        return Err("sd: high speed switch rejected");
    }
    set_clock(core, 50_000_000);
    Ok(true)
}

/// Card size in sectors from the CSD (SDHOST keeps the CRC byte, so RSP0
/// holds CSD bits 31:0).
fn capacity(r: &[u32; 4]) -> u64 {
    let bits = |hi: u32, lo: u32| -> u64 {
        let mut v = 0u64;
        for b in (lo..=hi).rev() {
            v = (v << 1) | ((r[(b / 32) as usize] >> (b % 32)) & 1) as u64;
        }
        v
    };
    if bits(127, 126) == 1 {
        (bits(69, 48) + 1) * 1024
    } else {
        let (c_size, mult, read_bl_len) = (bits(73, 62), bits(49, 47), bits(83, 80));
        ((c_size + 1) << (mult + 2)) << read_bl_len >> 9
    }
}

pub struct Card {
    rca: u32,
    block_addressing: bool,
    pub sectors: u64,
    pub fast: bool,
}

/// The card, identified, selected and clocked.
pub fn open() -> Result<Card, &'static str> {
    init(true)
}

fn init(fast: bool) -> Result<Card, &'static str> {
    pins();
    #[allow(unused_mut)]
    let mut core = 0;
    #[cfg(target_arch = "aarch64")]
    for tag in [0x0003_0002, 0x0003_0047, 0x0003_0004] {
        if let Some(v) = super::mbox::call(tag, [4, 0, 0]) {
            core = core.max(v[1]);
        }
    }
    let core = if core == 0 { 400_000_000 } else { core };
    reset_controller();
    set_clock(core, 400_000);
    let r = |index, arg, resp| cmd(index, arg, resp, 0);
    r(0, 0, Resp::None)?;
    let v2 = r(8, 0x1aa, Resp::R1).map(|v| v & 0xfff == 0x1aa).unwrap_or(false);
    let hcs = if v2 { 1 << 30 } else { 0 };
    let deadline = micros() + 2_000_000;
    let ocr = loop {
        r(55, 0, Resp::R1)?;
        let ocr = r(41, hcs | 0x00ff_8000, Resp::R3)?;
        if ocr & (1 << 31) != 0 {
            break ocr;
        }
        if micros() > deadline {
            return Err("sd: card never became ready");
        }
        delay_us(10_000);
    };
    let block_addressing = ocr & (1 << 30) != 0;
    cmd(2, 0, Resp::R2, 0)?;
    let rca = r(3, 0, Resp::R1)? >> 16;
    cmd(9, rca << 16, Resp::R2, 0)?;
    let sectors = capacity(&[rd(SDRSP0), rd(SDRSP0 + 4), rd(SDRSP0 + 8), rd(SDRSP0 + 12)]);
    r(7, rca << 16, Resp::R1b)?;
    r(55, rca << 16, Resp::R1)?;
    r(6, 2, Resp::R1)?; // 4-bit bus
    wr(SDHCFG, HCFG_SLOW_CARD | HCFG_WIDE_INT_BUS | HCFG_WIDE_EXT_BUS);
    if !block_addressing {
        r(16, SECTOR as u32, Resp::R1)?;
    }
    set_clock(core, 25_000_000);
    let negotiated = fast
        && match high_speed(core) {
            Ok(on) => on,
            Err(_) => return init(false),
        };
    Ok(Card { rca, block_addressing, sectors, fast: negotiated })
}

impl Card {
    fn addr(&self, sector: u64) -> u32 {
        if self.block_addressing { sector as u32 } else { (sector * SECTOR as u64) as u32 }
    }

    fn wait_ready(&self) -> Result<(), &'static str> {
        let deadline = micros() + 2_000_000;
        loop {
            let st = cmd(13, self.rca << 16, Resp::R1, 0)?;
            // READY_FOR_DATA, and in the "tran" state.
            if st & (1 << 8) != 0 && (st >> 9) & 0xf == 4 {
                return Ok(());
            }
            if micros() > deadline {
                return Err("sd: card stayed busy");
            }
        }
    }

    pub fn read(&mut self, sector: u64, buf: &mut [u8]) -> Result<(), &'static str> {
        match self.read_once(sector, buf) {
            Err(_) if self.fast => {
                *self = init(false)?;
                self.read_once(sector, buf)
            }
            r => r,
        }
    }

    fn read_once(&mut self, sector: u64, buf: &mut [u8]) -> Result<(), &'static str> {
        let count = buf.len() / SECTOR;
        if count == 0 || !buf.len().is_multiple_of(SECTOR) || sector + count as u64 > self.sectors {
            return Err("sd: bad read request");
        }
        wr(SDHBCT, SECTOR as u32);
        wr(SDHBLC, count as u32);
        let multi = count > 1;
        issue(if multi { 18 } else { 17 }, self.addr(sector), Resp::R1, CMD_READ)?;
        let mut i = 0;
        while i < buf.len() {
            let n = wait_fifo(false)?;
            for _ in 0..n {
                if i >= buf.len() {
                    break;
                }
                buf[i..i + 4].copy_from_slice(&rd(SDDATA).to_le_bytes());
                i += 4;
            }
        }
        finish()?;
        if multi {
            cmd(12, 0, Resp::R1b, 0)?;
        }
        wait_idle()
    }

    pub fn write(&mut self, sector: u64, buf: &[u8]) -> Result<(), &'static str> {
        match self.write_once(sector, buf) {
            Err(_) if self.fast => {
                *self = init(false)?;
                self.write_once(sector, buf)
            }
            r => r,
        }
    }

    fn write_once(&mut self, sector: u64, buf: &[u8]) -> Result<(), &'static str> {
        let count = buf.len() / SECTOR;
        if count == 0 || !buf.len().is_multiple_of(SECTOR) || sector + count as u64 > self.sectors {
            return Err("sd: bad write request");
        }
        wr(SDHBCT, SECTOR as u32);
        wr(SDHBLC, count as u32);
        let multi = count > 1;
        cmd(if multi { 25 } else { 24 }, self.addr(sector), Resp::R1, CMD_WRITE)?;
        let mut i = 0;
        while i < buf.len() {
            let n = wait_fifo(true)?;
            for _ in 0..n {
                if i >= buf.len() {
                    break;
                }
                wr(SDDATA, u32::from_le_bytes(buf[i..i + 4].try_into().unwrap()));
                i += 4;
            }
        }
        wait_idle()?;
        if multi {
            cmd(12, 0, Resp::R1b, 0)?;
        }
        self.wait_ready()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csd_v2_capacity() {
        // C_SIZE = 0x00ed_c7 (a 32 GB-class card): (C_SIZE + 1) * 1024.
        let mut r = [0u32; 4];
        r[3] = 1 << 30; // CSD_STRUCTURE = 1 at bits 127:126
        let c_size: u32 = 0x00_edc7;
        // Bits 69:48 straddle words 1 (63:32) and 2 (95:64).
        r[1] |= (c_size & 0xffff) << 16;
        r[2] |= c_size >> 16;
        assert_eq!(capacity(&r), (c_size as u64 + 1) * 1024);
    }

    #[test]
    fn the_divider_never_overclocks() {
        for core in [250_000_000u32, 400_000_000, 500_000_000] {
            for hz in [400_000u32, 25_000_000, 50_000_000] {
                assert!(core / (divider(core, hz) + 2) <= hz, "{core} {hz}");
            }
        }
    }
}
