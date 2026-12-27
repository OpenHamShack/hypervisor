//! Host/model reference for the transaction grammar in notes/ic9700-cal-backup.md.
//! No radio transport, firmware entry point, defaulting or repair operation.
//! These capabilities own their model borrow and expose no arbitrary command
//! or data-write method. The trusted adapters below are part of the proof.
//!
//! ```compile_fail
//! fn cannot_program(r: &mut ic9700::cal_backup::NorReader<'_>) {
//!     r.write_enable();
//! }
//! ```
//! ```compile_fail
//! use ic9700::cal_backup::ArrayRead;
//! let command = ArrayRead::PageProgram;
//! ```
//! ```compile_fail
//! fn cannot_write<T: hv_core::i2c::I2cTarget>(
//!     r: &mut ic9700::cal_backup::EepromReader<'_, T>
//! ) { r.write(&[0, 0, 42]); }
//! ```

use hv_core::{i2c::I2cTarget, mmio::{Ctx, Device}};
use rza1::spibsc::{self, Spibsc};

pub const HALF_SIZE: usize = 1 << 16;
pub const EEPROM_SIZE: usize = 4 * HALF_SIZE;
pub const NOR_SIZE: usize = 1 << 24;
pub const CHUNK: usize = 256;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Half { Ic191Low, Ic191High, Ic192Low, Ic192High }
impl Half {
    pub const ALL: [Self; 4] = [Self::Ic191Low, Self::Ic191High, Self::Ic192Low, Self::Ic192High];
    pub const fn slave(self) -> u8 { 0x50 + self as u8 }
}

/// Closed allowlist. No conversion from a caller-supplied opcode exists.
#[derive(Clone, Copy, Debug)]
pub enum ArrayRead { Read, FastRead }
impl ArrayRead {
    const fn opcode(self) -> u8 {
        match self { Self::Read => 0x03, Self::FastRead => 0x0b }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error { Bounds, Nack, Timeout, BusyOrEnabled, Identity, StatusChanged }

/// Fault injection at a wire/controller operation, before or after its side
/// effect. A timeout may therefore have consumed a byte. Cleanup cannot use
/// a new opcode or append write data. The fault fires only once.
/// Steps span the entire public operation, including every chunk of `image`.
#[derive(Clone, Copy, Debug)]
pub struct Fault {
    pub step: usize,
    pub after: bool,
    pub error: Error,
}

#[derive(Default)]
struct Probe { fault: Option<Fault>, steps: usize }
impl Probe {
    fn step<T>(&mut self, action: impl FnOnce() -> T) -> Result<T, Error> {
        let at = self.steps;
        self.steps += 1;
        let fault = self.fault.filter(|f| f.step == at);
        if let Some(f) = fault { self.fault = None; if !f.after { return Err(f.error); } }
        let result = action();
        if let Some(f) = fault { return Err(f.error); }
        Ok(result)
    }
}

/// A borrow of hv's EEPROM target, narrowed to random reads. OHS must mirror
/// this grammar in its RIIC0 adapter, with bounded waits at every operation.
pub struct EepromReader<'a, T> { target: &'a mut T, probe: Probe }
impl<'a, T: I2cTarget> EepromReader<'a, T> {
    pub fn new(target: &'a mut T) -> Self { Self { target, probe: Probe::default() } }
    pub fn inject(&mut self, fault: Fault) { self.probe.fault = Some(fault); }
    pub fn steps(&self) -> usize { self.probe.steps }

    pub fn read(&mut self, half: Half, address: u16, out: &mut [u8]) -> Result<(), Error> {
        self.probe.steps = 0;
        self.read_chunk(half, address, out)
    }

    fn read_chunk(&mut self, half: Half, address: u16, out: &mut [u8]) -> Result<(), Error> {
        if out.is_empty() || out.len() > CHUNK || address as usize + out.len() > HALF_SIZE {
            return Err(Error::Bounds);
        }
        let result = (|| {
            if !self.probe.step(|| self.target.start(0, half.slave(), false))? { return Err(Error::Nack); }
            for byte in address.to_be_bytes() {
                if !self.probe.step(|| self.target.write(byte))? { return Err(Error::Nack); }
            }
            if !self.probe.step(|| self.target.start(0, half.slave(), true))? { return Err(Error::Nack); }
            let n = out.len();
            for (i, byte) in out.iter_mut().enumerate() {
                *byte = self.probe.step(|| self.target.read(i + 1 < n))?;
            }
            self.probe.step(|| self.target.stop(0))
        })();
        if result.is_err() {
            // No blind recovery clocks: STOP/release only. An OHS adapter
            // must abort if it cannot release the bus within its deadline.
            self.target.stop(0);
            out.fill(0);
        }
        result
    }

    /// Physical order 50,51,52,53; no logical normalization or interleave loss.
    pub fn image(&mut self, out: &mut [u8]) -> Result<(), Error> {
        if out.len() != EEPROM_SIZE { return Err(Error::Bounds); }
        self.probe.steps = 0;
        for (half, bytes) in Half::ALL.into_iter().zip(out.chunks_mut(HALF_SIZE)) {
            for (n, chunk) in bytes.chunks_mut(CHUNK).enumerate() {
                if let Err(e) = self.read_chunk(half, (n * CHUNK) as u16, chunk) {
                    out.fill(0); return Err(e);
                }
            }
        }
        Ok(())
    }
}

/// The actual hv SPIBSC/NOR model, narrowed to READ, FAST_READ, RDID and
/// RDSR. Construction requires an already configured, idle controller with
/// an attached 16 MiB array. It does not take the CPLD bus or reset peers.
pub struct NorReader<'a> { target: &'a mut Spibsc, probe: Probe }
impl<'a> NorReader<'a> {
    pub fn new(target: &'a mut Spibsc) -> Result<Self, Error> {
        if target.flash().is_none_or(|b| b.len() != NOR_SIZE) { return Err(Error::Bounds); }
        if target.read(&Ctx::default(), spibsc::CMNSR, 4) & 3 != 1 { return Err(Error::BusyOrEnabled); }
        let mut r = Self { target, probe: Probe::default() };
        // Observe, never clear, a pre-existing WIP/WEL/error condition.
        if r.status()? & 0x63 != 0 { return Err(Error::BusyOrEnabled); }
        if r.identity()? != [1, 0x20, 0x18] { return Err(Error::Identity); }
        Ok(r)
    }
    pub fn inject(&mut self, fault: Fault) { self.probe.fault = Some(fault); }
    pub fn steps(&self) -> usize { self.probe.steps }

    fn register(&mut self, at: u32, value: u32) -> Result<(), Error> {
        self.probe.step(|| self.target.write(&Ctx::default(), at, 4, value))
    }
    fn receive(&mut self) -> Result<u32, Error> {
        self.probe.step(|| self.target.read(&Ctx::default(), spibsc::SMRDR0, 4))
    }

    // Private opcode argument: only fixed READ/FAST_READ/RDID/RDSR values reach it.
    fn transaction(&mut self, opcode: u8, address: Option<u32>, out: &mut [u8]) -> Result<(), Error> {
        let result = (|| {
            self.register(spibsc::SMCMR, u32::from(opcode) << 16)?;
            if let Some(a) = address { self.register(spibsc::SMADR, a)?; }
            // FAST_READ uses eight dummy clocks; ordinary READ has none.
            if opcode == 0x0b { self.register(0x60, 7)?; }
            let mut at = 0;
            while at < out.len() {
                let n = if out.len() - at >= 4 { 4 } else { 1 };
                let first = at == 0;
                let mut enr = if n == 4 { 0xf } else { 8 };
                if first {
                    enr |= 0x4000;
                    if address.is_some() { enr |= 0x700; }
                    if opcode == 0x0b { enr |= 0x8000; }
                }
                self.register(spibsc::SMENR, enr)?;
                // SPIRE|SPIE, optional SSLKP; SPIWE is never set.
                self.register(spibsc::SMCR, 5 | if at + n < out.len() { 0x100 } else { 0 })?;
                let bytes = self.receive()?.to_le_bytes();
                out[at..at+n].copy_from_slice(&bytes[..n]);
                at += n;
            }
            Ok(())
        })();
        if result.is_err() {
            // Model CS release: a continuation with no command/address/data.
            // No WREN, WRDI, CLSR, reset command or WRR recovery sequence.
            self.target.write(&Ctx::default(), spibsc::SMENR, 4, 0);
            self.target.write(&Ctx::default(), spibsc::SMCR, 4, 1);
            out.fill(0);
        }
        result
    }

    pub fn read(&mut self, kind: ArrayRead, address: u32, out: &mut [u8]) -> Result<(), Error> {
        if out.is_empty() || out.len() > CHUNK || address as usize >= NOR_SIZE
            || out.len() > NOR_SIZE - address as usize { return Err(Error::Bounds); }
        self.probe.steps = 0;
        self.transaction(kind.opcode(), Some(address), out)
    }
    pub fn identity(&mut self) -> Result<[u8; 3], Error> {
        self.probe.steps = 0;
        let mut out = [0; 3]; self.transaction(0x9f, None, &mut out)?; Ok(out)
    }
    pub fn status(&mut self) -> Result<u8, Error> {
        self.probe.steps = 0;
        self.status_inner()
    }
    fn status_inner(&mut self) -> Result<u8, Error> {
        let mut out = [0]; self.transaction(5, None, &mut out)?; Ok(out[0])
    }
    pub fn image(&mut self, out: &mut [u8]) -> Result<(), Error> {
        if out.len() != NOR_SIZE { return Err(Error::Bounds); }
        self.probe.steps = 0;
        out.fill(0);
        let before = self.status_inner()?;
        if before & 0x63 != 0 { return Err(Error::BusyOrEnabled); }
        for (n, chunk) in out.chunks_mut(CHUNK).enumerate() {
            if let Err(e) = self.transaction(ArrayRead::Read.opcode(), Some((n * CHUNK) as u32), chunk) {
                out.fill(0); return Err(e);
            }
        }
        let result = self.status_inner().and_then(|after| unchanged_status(before, after));
        if result.is_err() { out.fill(0); }
        result
    }
}

fn unchanged_status(before: u8, after: u8) -> Result<(), Error> {
    if after & 0x63 != 0 { return Err(Error::BusyOrEnabled); }
    if before != after { return Err(Error::StatusChanged); }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protection_changes_fail_without_authorizing_repair() {
        for (before, after) in [(0, 0x1c), (0x1c, 0), (0, 0x80), (0x80, 0)] {
            assert_eq!(unchanged_status(before, after), Err(Error::StatusChanged));
        }
        for status in [1, 2, 0x20, 0x40] {
            assert_eq!(unchanged_status(0, status), Err(Error::BusyOrEnabled));
        }
        for status in [0, 0x1c, 0x80, 0x9c] {
            assert_eq!(unchanged_status(status, status), Ok(()));
        }
    }
}
