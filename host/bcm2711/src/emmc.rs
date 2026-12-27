//! The legacy EMMC controller (an Arasan SDHCI, `mmcnr@7e300000` in the
//! board's device tree) on GPIO 34-39 at ALT3: the Wi-Fi chip's SDIO bus.
//! The card is on EMMC2, which hv never touches; nothing else uses this
//! one, so core 3 owns it outright.
//!
//! The sibling kernel's kernel/src/sdhci.rs (same owner), proven on this board
//! with the same chip, with its kernel services replaced by ours: the
//! counter for time, the mailbox for the base clock, and this crate's
//! GPIO. Register layout and bits are Broadcom's BCM2835 ARM Peripherals
//! section 5 (the standard SDHCI set, with the quirk that only 32-bit
//! accesses work, so the 8- and 16-bit registers are written in the words
//! that hold them). Data moves by programmed I/O through the DATA port:
//! Wi-Fi frames are small, and the sibling kernel has run it that way all along.
//!
//! The controller is polled (every interrupt masked from signalling, all
//! status visible), as everything on core 3 is.

// The registers and their bits are used only on the board; the host tests
// run the divider arithmetic alone.
#![cfg_attr(not(target_arch = "aarch64"), allow(dead_code, unused_imports))]

use crate::{PERIPH, gpio};

const BASE: usize = PERIPH + 0x30_0000;
const BLKSIZECNT: usize = BASE + 0x04;
const ARG1: usize = BASE + 0x08;
const CMDTM: usize = BASE + 0x0C;
const RESP0: usize = BASE + 0x10;
const DATA: usize = BASE + 0x20;
const STATUS: usize = BASE + 0x24;
const CONTROL0: usize = BASE + 0x28;
const CONTROL1: usize = BASE + 0x2C;
const INTERRUPT: usize = BASE + 0x30;
const IRPT_MASK: usize = BASE + 0x34;
const IRPT_EN: usize = BASE + 0x38;

// CMDTM.
const TM_BLKCNT_EN: u32 = 1 << 1;
const TM_DAT_DIR_READ: u32 = 1 << 4;
const TM_MULTI_BLOCK: u32 = 1 << 5;
const RSPNS_48: u32 = 2 << 16;
const RSPNS_48_BUSY: u32 = 3 << 16;
const CRCCHK_EN: u32 = 1 << 19;
const IXCHK_EN: u32 = 1 << 20;
const ISDATA: u32 = 1 << 21;

// STATUS.
const CMD_INHIBIT: u32 = 1 << 0;
const DAT_INHIBIT: u32 = 1 << 1;

// CONTROL0.
const HCTL_DWIDTH: u32 = 1 << 1;
/// SDHCI's power control byte (3.3 V, on): reserved on the BCM2835 per its
/// datasheet, harmless there, and what a generic SDHCI wants first.
const POWER_3V3_ON: u32 = 0x0F << 8;

// CONTROL1.
const CLK_INTLEN: u32 = 1 << 0;
const CLK_STABLE: u32 = 1 << 1;
const CLK_EN: u32 = 1 << 2;
const DATA_TOUNIT_MAX: u32 = 0xE << 16;
const SRST_HC: u32 = 1 << 24;
const SRST_CMD: u32 = 1 << 25;
const SRST_DATA: u32 = 1 << 26;

// INTERRUPT.
const CMD_DONE: u32 = 1 << 0;
const DATA_DONE: u32 = 1 << 1;
const WRITE_RDY: u32 = 1 << 4;
const READ_RDY: u32 = 1 << 5;
const ERR: u32 = 1 << 15;
const CTO_ERR: u32 = 1 << 16;
const DTO_ERR: u32 = 1 << 20;
const ALL: u32 = 0xFFFF_FFFF;

/// The mailbox's clock id for EMMC.
const CLOCK_EMMC: u32 = 1;
/// The firmware's usual EMMC clock on this chip, assumed when the mailbox
/// gives none (the sibling kernel read 250 MHz on this board, 16 Nov).
const DEFAULT_BASE_CLOCK: u32 = 200_000_000;

/// A command's response, as the SDIO side needs them: R4 is framed as R3
/// (no CRC, no index), R5 and R6 as R1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Resp {
    None,
    R1,
    R1b,
    R3,
}

/// A command's data stage: whole blocks.
pub enum Data<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}

pub struct Emmc {
    base_clock: u32,
}

/// The SDHCI 3 10-bit divider for `hz` from `base`: card clock = base /
/// (2 * div), never faster than asked; 0x3FF at most.
pub const fn divider(base: u32, hz: u32) -> u32 {
    let hz = if hz == 0 { 1 } else { hz };
    let d = base.div_ceil(2 * hz);
    if d > 0x3FF { 0x3FF } else { d }
}

/// CONTROL1's clock fields for divider `div` (bits 15:8 its low byte,
/// 7:6 its high two bits).
pub const fn clock_bits(div: u32) -> u32 {
    (div & 0xFF) << 8 | ((div >> 8) & 3) << 6
}

#[cfg(target_arch = "aarch64")]
impl Emmc {
    /// Take GPIO 34-39 for the controller (ALT3; command and data lines
    /// pulled up as SDIO wants, the clock not), reset it and start the
    /// clock at 400 kHz for identification.
    pub fn wifi() -> Result<Emmc, &'static str> {
        for pin in 34..40 {
            gpio::set_function(pin, gpio::Function::Alt3);
        }
        for pin in 35..40 {
            gpio::set_pull(pin, gpio::Pull::Up);
        }
        gpio::set_pull(34, gpio::Pull::None);
        let base_clock = match crate::mbox::call(0x0003_0002, [CLOCK_EMMC, 0, 0]) {
            Some([_, hz]) if hz != 0 => hz,
            _ => DEFAULT_BASE_CLOCK,
        };
        wr(CONTROL0, 0);
        wr(CONTROL1, SRST_HC);
        wait_clear(CONTROL1, SRST_HC | SRST_CMD | SRST_DATA, "emmc: reset did not finish")?;
        wr(CONTROL0, POWER_3V3_ON);
        wr(IRPT_EN, 0);
        wr(IRPT_MASK, ALL);
        wr(INTERRUPT, ALL);
        let mut e = Emmc { base_clock };
        e.set_clock(400_000);
        Ok(e)
    }

    pub fn base_clock(&self) -> u32 {
        self.base_clock
    }

    /// A command, with a data stage of whole `block`-byte blocks if one is
    /// given. SDIO's CMD53 counts its own blocks, so no auto CMD12.
    pub fn command(&mut self, index: u32, arg: u32, resp: Resp, data: Option<(Data<'_>, usize)>) -> Result<u32, &'static str> {
        let has_data = data.is_some();
        wait_clear(STATUS, if has_data || resp == Resp::R1b { CMD_INHIBIT | DAT_INHIBIT } else { CMD_INHIBIT }, "emmc: controller busy")?;
        wr(INTERRUPT, ALL);
        let mut tm = (index & 0x3F) << 24
            | match resp {
                Resp::None => 0,
                Resp::R3 => RSPNS_48,
                Resp::R1 => RSPNS_48 | CRCCHK_EN | IXCHK_EN,
                Resp::R1b => RSPNS_48_BUSY | CRCCHK_EN | IXCHK_EN,
            };
        if let Some((d, block)) = &data {
            let len = match d {
                Data::Read(b) => b.len(),
                Data::Write(b) => b.len(),
            };
            if *block == 0 || *block > 2048 || len % block != 0 || len == 0 {
                return Err("emmc: transfer not whole blocks");
            }
            let blocks = (len / block) as u32;
            wr(BLKSIZECNT, blocks << 16 | *block as u32);
            tm |= ISDATA | TM_BLKCNT_EN;
            if blocks > 1 {
                tm |= TM_MULTI_BLOCK;
            }
            if matches!(d, Data::Read(_)) {
                tm |= TM_DAT_DIR_READ;
            }
        }
        wr(ARG1, arg);
        wr(CMDTM, tm);
        self.wait(CMD_DONE, "emmc: command timed out")?;
        let r = rd(RESP0);
        match data {
            Some((Data::Read(buf), block)) => {
                for chunk in buf.chunks_mut(block) {
                    self.wait(READ_RDY, "emmc: read timed out")?;
                    for w in chunk.chunks_mut(4) {
                        w.copy_from_slice(&rd(DATA).to_le_bytes()[..w.len()]);
                    }
                }
                self.wait(DATA_DONE, "emmc: read did not finish")?;
            }
            Some((Data::Write(buf), block)) => {
                for chunk in buf.chunks(block) {
                    self.wait(WRITE_RDY, "emmc: write timed out")?;
                    for w in chunk.chunks(4) {
                        let mut word = [0; 4];
                        word[..w.len()].copy_from_slice(w);
                        wr(DATA, u32::from_le_bytes(word));
                    }
                }
                self.wait(DATA_DONE, "emmc: write did not finish")?;
            }
            None if resp == Resp::R1b => self.wait(DATA_DONE, "emmc: card stayed busy")?,
            None => {}
        }
        Ok(r)
    }

    /// Wait for `bit` in INTERRUPT and clear it. An error bit resets the
    /// command and data lines, as SDHCI requires before the next command.
    fn wait(&mut self, bit: u32, timeout: &'static str) -> Result<(), &'static str> {
        let deadline = crate::micros() + 1_000_000;
        loop {
            let i = rd(INTERRUPT);
            if i & ERR != 0 {
                wr(INTERRUPT, ALL);
                wr(CONTROL1, rd(CONTROL1) | SRST_CMD | SRST_DATA);
                let _ = wait_clear(CONTROL1, SRST_CMD | SRST_DATA, "");
                return Err(if i & CTO_ERR != 0 {
                    "emmc: no response"
                } else if i & DTO_ERR != 0 {
                    "emmc: data timed out"
                } else {
                    "emmc: CRC or framing error"
                });
            }
            if i & bit != 0 {
                wr(INTERRUPT, bit);
                return Ok(());
            }
            if crate::micros() > deadline {
                return Err(timeout);
            }
        }
    }

    /// The card clock: stopped while the divider changes, then enabled
    /// once the internal clock is stable.
    pub fn set_clock(&mut self, hz: u32) {
        let div = divider(self.base_clock, hz);
        let c1 = rd(CONTROL1) & !(CLK_EN | 0xFFC0 | 0xF_0000);
        wr(CONTROL1, c1);
        wr(CONTROL1, c1 | CLK_INTLEN | DATA_TOUNIT_MAX | clock_bits(div));
        let deadline = crate::micros() + 100_000;
        while rd(CONTROL1) & CLK_STABLE == 0 && crate::micros() < deadline {}
        wr(CONTROL1, rd(CONTROL1) | CLK_EN);
        crate::delay_us(2_000);
    }

    /// The 4-bit data bus.
    pub fn set_wide(&mut self) {
        wr(CONTROL0, rd(CONTROL0) | HCTL_DWIDTH);
    }
}

#[cfg(target_arch = "aarch64")]
fn rd(a: usize) -> u32 {
    crate::rd(a)
}

#[cfg(target_arch = "aarch64")]
fn wr(a: usize, v: u32) {
    crate::wr(a, v)
}

#[cfg(target_arch = "aarch64")]
fn wait_clear(reg: usize, bits: u32, what: &'static str) -> Result<(), &'static str> {
    let deadline = crate::micros() + 100_000;
    while rd(reg) & bits != 0 {
        if crate::micros() > deadline {
            return Err(what);
        }
    }
    Ok(())
}

/// WL_ON, the Wi-Fi chip's power and reset line: not a SoC GPIO on the
/// Pi 400 and Pi 4 but line 1 of the firmware's GPIO expander (expander
/// pin 129 in the property interface), as the sibling kernel's wifi.rs drives it.
/// SET is not answered; GET says whether it took, which is what this
/// returns. The firmware leaves it high from boot, so the chip may still be
/// running whatever the last image loaded into it: the caller holds it low
/// for 100 ms to reset it, then gives the chip's ROM 250 ms.
#[cfg(target_arch = "aarch64")]
pub fn wl_on(on: bool) -> bool {
    const SET_GPIO_STATE: u32 = 0x0003_8041;
    const GET_GPIO_STATE: u32 = 0x0003_0041;
    const WL_ON: u32 = 129;
    let _ = crate::mbox::call(SET_GPIO_STATE, [WL_ON, on as u32, 0]);
    matches!(crate::mbox::call(GET_GPIO_STATE, [WL_ON, 0, 0]), Some([0, s]) if s == on as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identification_clock_is_at_most_400_khz() {
        // 250 MHz, this board's EMMC clock: 313 gives 399.4 kHz.
        let d = divider(250_000_000, 400_000);
        assert_eq!(d, 313);
        assert!(250_000_000 / (2 * d) <= 400_000);
    }

    #[test]
    fn transfer_clock_never_exceeds_25_mhz() {
        for base in [100_000_000, 200_000_000, 250_000_000] {
            let d = divider(base, 25_000_000);
            assert!(base / (2 * d) <= 25_000_000, "{base}");
        }
    }

    #[test]
    fn divider_saturates_and_splits_across_the_fields() {
        assert_eq!(divider(250_000_000, 1), 0x3FF);
        assert_eq!(clock_bits(0x3FF), 0xFF << 8 | 3 << 6);
        assert_eq!(clock_bits(5), 5 << 8);
    }
}
