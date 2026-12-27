//! Fail closed after a device failure. Keep this wrapper alive across remounts
//! and driver reidentification; only a new boot may unlock writes. Reads stay
//! available for diagnostics. No cleanup writes are attempted on a failed card.
use crate::{BlockDevice, Error, Result};

pub struct WriteGuard<D> {
    dev: D,
    locked: bool,
}
impl<D> WriteGuard<D> {
    pub const fn new(dev: D) -> Self { Self { dev, locked: false } }
    pub fn locked(&self) -> bool { self.locked }
    fn observe<T>(&mut self, r: Result<T>) -> Result<T> {
        if matches!(r, Err(Error::Io | Error::Verify | Error::WriteLocked)) { self.locked = true; }
        r
    }
}
impl<D: BlockDevice> BlockDevice for WriteGuard<D> {
    fn sectors(&self) -> u64 { self.dev.sectors() }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> Result<()> {
        let r = self.dev.read(lba, bytes);
        self.observe(r)
    }
    fn write(&mut self, lba: u64, bytes: &[u8]) -> Result<()> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.write(lba, bytes);
        self.observe(r)
    }
    fn flush(&mut self) -> Result<()> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.flush();
        self.observe(r)
    }
    fn poison(&mut self) {
        self.locked = true;
        self.dev.poison();
    }
    fn legacy_writes(&self) -> bool { self.dev.legacy_writes() }
    fn begin_transaction(&mut self) -> Result<()> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.begin_transaction();
        self.observe(r)
    }
    fn end_transaction(&mut self) -> Result<()> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.end_transaction();
        self.observe(r)
    }
    fn abort_transaction(&mut self) -> Result<bool> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.abort_transaction();
        self.observe(r)
    }
    fn boot_write(&mut self, lba: u64, bytes: &[u8]) -> Result<()> {
        if self.locked { return Err(Error::WriteLocked); }
        let r = self.dev.boot_write(lba, bytes);
        self.observe(r)
    }
    fn verification_failed(&mut self) {
        self.locked = true;
        self.dev.verification_failed();
    }
}
