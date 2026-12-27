//! SDIO-only identification. Memory commands (ACMD41, CMD16, CMD12) must
//! never reach this bus: F2 is a FIFO, not a memory card.
use crate::Result;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    None,
    R4,
    R5,
    R6,
    R1b,
}
pub enum Data<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}
pub trait Host {
    fn command(
        &mut self,
        index: u8,
        arg: u32,
        response: Response,
        data: Option<(Data<'_>, usize)>,
    ) -> Result<u32>;
    fn clock(&mut self, hz: u32);
    fn wide(&mut self);
    fn now_ms(&self) -> u64;
    fn delay_ms(&mut self, ms: u32);
}

pub struct Sdio<H> {
    pub host: H,
    blocks: [usize; 8],
    pub rca: u16,
    /// CCCR I/O Enable as found at enumeration (0 on a freshly powered chip).
    pub stale_functions: u8,
}
impl<H: Host> Sdio<H> {
    pub fn new(host: H) -> Self {
        Self {
            host,
            blocks: [0; 8],
            rca: 0,
            stale_functions: 0,
        }
    }
    pub fn enumerate(&mut self) -> Result<()> {
        self.host.clock(400_000);
        self.host.command(0, 0, Response::None, None)?;
        let ocr = self.host.command(5, 0, Response::R4, None)?;
        if (ocr >> 28) & 7 < 2 || ocr & 0x0030_0000 == 0 {
            return Err("sdio: no compatible 3.3V functions");
        }
        let end = self.host.now_ms() + 1000;
        loop {
            if self
                .host
                .command(5, ocr & 0x0030_0000, Response::R4, None)?
                & (1 << 31)
                != 0
            {
                break;
            }
            if self.host.now_ms() >= end {
                return Err("sdio: CMD5 ready timeout");
            }
            self.host.delay_ms(1);
        }
        let r = self.host.command(3, 0, Response::R6, None)?;
        if r & 0xe000 != 0 || r >> 16 == 0 {
            return Err("sdio: RCA rejected");
        }
        self.rca = (r >> 16) as u16;
        self.host
            .command(7, (self.rca as u32) << 16, Response::R1b, None)?;
        // Functions still enabled mean the chip kept its state across our
        // power pulse (a reboot without a power cut): its firmware was
        // running. On board 2, every first bring-up after such a reboot
        // failed waiting for F2 and the retry ten seconds later worked.
        // Start from a fresh card's state, everything disabled, and keep
        // what was found for the log.
        self.stale_functions = self.read8(0, 2)?;
        if self.stale_functions != 0 {
            self.write8(0, 2, 0)?;
        }
        self.write8(0, 7, 2)?;
        self.host.wide();
        self.host.clock(25_000_000);
        self.block_size(1, 64)?;
        self.block_size(2, 512)?;
        self.enable(1)?;
        self.write8(0, 4, 7)?;
        Ok(())
    }
    fn r5(r: u32) -> Result<u32> {
        if r & 0xcb00 != 0 {
            Err("sdio: R5 CRC/command/function/range error")
        } else {
            Ok(r)
        }
    }
    pub fn read8(&mut self, function: u8, addr: u32) -> Result<u8> {
        Self::address(function, addr)?;
        Self::r5(
            self.host
                .command(52, (function as u32) << 28 | addr << 9, Response::R5, None)?,
        )
        .map(|r| r as u8)
    }
    pub fn write8(&mut self, function: u8, addr: u32, value: u8) -> Result<()> {
        Self::address(function, addr)?;
        Self::r5(self.host.command(
            52,
            1 << 31 | (function as u32) << 28 | addr << 9 | value as u32,
            Response::R5,
            None,
        )?)
        .map(|_| ())
    }
    fn address(f: u8, a: u32) -> Result<()> {
        if f > 7 || a > 0x1ffff {
            Err("sdio: address out of range")
        } else {
            Ok(())
        }
    }
    pub fn block_size(&mut self, f: u8, size: usize) -> Result<()> {
        if f == 0 || f > 7 || size == 0 || size > 2048 {
            return Err("sdio: invalid block size");
        }
        self.write8(0, (f as u32) * 0x100 + 0x10, size as u8)?;
        self.write8(0, (f as u32) * 0x100 + 0x11, (size >> 8) as u8)?;
        self.blocks[f as usize] = size;
        Ok(())
    }
    pub fn enable(&mut self, f: u8) -> Result<()> {
        if !(1..=7).contains(&f) {
            return Err("sdio: invalid function");
        }
        let enabled = self.read8(0, 2)?;
        self.write8(0, 2, enabled | (1 << f))?;
        self.wait8(0, 3, 1 << f, 1 << f, "sdio: function ready timeout")
    }
    pub fn wait8(
        &mut self,
        f: u8,
        addr: u32,
        mask: u8,
        value: u8,
        error: &'static str,
    ) -> Result<()> {
        let end = self.host.now_ms() + 2000;
        loop {
            if self.read8(f, addr)? & mask == value {
                return Ok(());
            }
            if self.host.now_ms() >= end {
                return Err(error);
            }
            self.host.delay_ms(1);
        }
    }
    /// Pending CCCR interrupts are inspected, never delivered to an ISR.
    pub fn pending(&mut self) -> Result<u8> {
        self.read8(0, 5)
    }
    pub fn read(&mut self, f: u8, addr: u32, increment: bool, data: &mut [u8]) -> Result<()> {
        self.transfer(f, addr, increment, Data::Read(data))
    }
    pub fn write(&mut self, f: u8, addr: u32, increment: bool, data: &[u8]) -> Result<()> {
        self.transfer(f, addr, increment, Data::Write(data))
    }
    fn transfer(&mut self, f: u8, mut addr: u32, inc: bool, mut data: Data<'_>) -> Result<()> {
        Self::address(f, addr)?;
        let len = match &data {
            Data::Read(b) => b.len(),
            Data::Write(b) => b.len(),
        };
        if inc && len > 0x20000 - addr as usize {
            return Err("sdio: transfer crosses function");
        }
        let mut done = 0;
        while done < len {
            let block = self.blocks[f as usize];
            let blocks = (len - done).checked_div(block).unwrap_or(0).min(511);
            let (n, size, count, mode) = if blocks > 0 {
                (blocks * block, block, blocks, 1 << 27)
            } else {
                let n = (len - done).min(512);
                (n, n, n & 511, 0)
            };
            let write = matches!(data, Data::Write(_));
            let arg = (write as u32) << 31
                | (f as u32) << 28
                | mode
                | (inc as u32) << 26
                | addr << 9
                | count as u32;
            let part = match &mut data {
                Data::Read(b) => Data::Read(&mut b[done..done + n]),
                Data::Write(b) => Data::Write(&b[done..done + n]),
            };
            Self::r5(
                self.host
                    .command(53, arg, Response::R5, Some((part, size)))?,
            )?;
            done += n;
            if inc {
                addr += n as u32;
            }
        }
        Ok(())
    }
}
