//! A 24Cxx-family serial EEPROM, any size, as an `hv_core::i2c::I2cTarget`.
//!
//! What a board fits (size, page size, address) and what is in it are the
//! radio's facts, so all three come from the caller: this is the part's
//! behaviour only. icom-emu used QEMU's own at24c model for the IC-7300's
//! settings EEPROM (a GT24C128B on RIIC2); this is ours, written from the
//! 24Cxx datasheet behaviour that model and the firmware agree on.
//!
//! Modelled:
//! - Addressing. Parts above 2 KiB (24C32 onwards) take a two-byte word
//!   address after the device address. Smaller ones take one byte, and
//!   from 24C04 to 24C16 the device address's low bits are the word
//!   address's high bits, so the part answers on N/256 consecutive device
//!   addresses.
//! - Page writes: the word address increments within its page and wraps
//!   to the page's start, as on the part, so a driver that overruns a
//!   page overwrites its beginning rather than the next page.
//! - Sequential reads run on across pages and wrap at the end of memory.
//! - Current-address reads (a read with no address phase) continue from
//!   where the last access left off.
//!
//! Not modelled: the write cycle. A real part NACKs its address for a few
//! milliseconds after a write's stop (ACK polling). The stop's time is
//! there to model it with, but the IC-7300 firmware ran for months under
//! QEMU's at24c, which does not model it either, and NACKing on a guess at
//! tWR could only make a working driver fail. Bytes are written as they
//! arrive, not at the stop, for the same reason as at24c.

use hv_core::i2c::I2cTarget;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Phase {
    /// Not selected: ignoring bytes until a start addresses us.
    Idle,
    /// Write selected, `n` word-address bytes received so far.
    Addr(u8),
    /// Writing data.
    Data,
    /// Reading.
    Read,
}

/// Opt-in wire audit. Counts attempts even though this functional model
/// applies data immediately (rather than at STOP). No payload is recorded.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct WriteAudit {
    pub data_bytes: u64,
    pub write_stops: u64,
    pending_data: bool,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Eeprom24<const N: usize> {
    mem: [u8; N],
    /// The 7-bit device address with any block-select bits clear (0x50 for
    /// A2-A0 tied low).
    dev: u8,
    page: usize,
    ptr: usize,
    phase: Phase,
    dirty: bool,
    audit: Option<WriteAudit>,
}

impl<const N: usize> Eeprom24<N> {
    /// An `N`-byte part at `dev` with `page`-byte write pages, every byte
    /// `fill` (0xff on a new part; icom-emu's empty EEPROM was 0x00).
    pub const fn new(dev: u8, page: usize, fill: u8) -> Self {
        assert!(N.is_power_of_two() && N >= 128 && page.is_power_of_two() && page <= N);
        Eeprom24 { mem: [fill; N], dev, page, ptr: 0, phase: Phase::Idle, dirty: false, audit: None }
    }

    /// Word-address bytes after the device address: 2 above 2 KiB.
    const fn addr_bytes() -> u8 {
        if N > 2048 { 2 } else { 1 }
    }

    /// Device addresses the part answers on (more than one for a 24C04-16).
    const fn blocks() -> u8 {
        if N > 2048 || N <= 256 { 1 } else { (N / 256) as u8 }
    }

    /// Replace the contents from the start with `bytes` (at most N used;
    /// the rest keep what they had). Not a guest write: not dirty.
    pub fn load(&mut self, bytes: &[u8]) {
        let n = bytes.len().min(N);
        self.mem[..n].copy_from_slice(&bytes[..n]);
    }

    pub fn contents(&self) -> &[u8; N] {
        &self.mem
    }

    /// Arm only on an idle, freshly seeded model; never reset mid-proof.
    pub fn audit_writes(&mut self) {
        assert!(self.phase == Phase::Idle);
        self.audit = Some(WriteAudit::default());
    }

    pub fn write_audit(&self) -> Option<WriteAudit> {
        self.audit
    }

    /// Whether the guest wrote anything since the last call: the board
    /// persists the contents when it says so.
    pub fn take_dirty(&mut self) -> bool {
        core::mem::take(&mut self.dirty)
    }
}

impl<const N: usize> I2cTarget for Eeprom24<N> {
    fn start(&mut self, _now_ns: u64, addr: u8, read: bool) -> bool {
        let block = addr.wrapping_sub(self.dev);
        if block >= Self::blocks() {
            self.phase = Phase::Idle;
            return false;
        }
        if read {
            // A read starts at the current address; for a small part the
            // device address chooses the 256-byte block.
            if Self::blocks() > 1 {
                self.ptr = (block as usize) << 8 | (self.ptr & 0xff);
            }
            self.phase = Phase::Read;
        } else {
            self.ptr = if Self::blocks() > 1 { (block as usize) << 8 } else { 0 };
            self.phase = Phase::Addr(0);
        }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        match self.phase {
            Phase::Idle | Phase::Read => false,
            Phase::Addr(n) => {
                // One address byte replaces the low eight bits and keeps
                // the block the device address chose; two shift in.
                self.ptr = if Self::addr_bytes() == 1 { (self.ptr & !0xff) | byte as usize } else { (self.ptr << 8) | byte as usize } & (N - 1);
                self.phase = if n + 1 == Self::addr_bytes() { Phase::Data } else { Phase::Addr(n + 1) };
                true
            }
            Phase::Data => {
                if let Some(audit) = &mut self.audit {
                    audit.data_bytes = audit.data_bytes.saturating_add(1);
                    audit.pending_data = true;
                }
                self.mem[self.ptr] = byte;
                self.dirty = true;
                let base = self.ptr & !(self.page - 1);
                self.ptr = base | ((self.ptr + 1) & (self.page - 1));
                true
            }
        }
    }

    fn read(&mut self, _ack: bool) -> u8 {
        if self.phase != Phase::Read {
            return 0xff;
        }
        let b = self.mem[self.ptr];
        self.ptr = (self.ptr + 1) & (N - 1);
        b
    }

    fn stop(&mut self, _now_ns: u64) {
        if let Some(audit) = &mut self.audit
            && core::mem::take(&mut audit.pending_data) {
            audit.write_stops = audit.write_stops.saturating_add(1);
        }
        self.phase = Phase::Idle;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn audit_address_only_stop_restart_and_same_value_data() {
        let mut e: Eeprom24<65536> = Eeprom24::new(0x50, 256, 0xff);
        e.audit_writes();
        write(&mut e, 0x50, &[0x12, 0x34]);
        assert!(e.start(0, 0x50, false));
        assert!(e.write(0x12) && e.write(0x34));
        assert!(e.start(0, 0x50, true));
        assert_eq!(e.read(false), 0xff);
        e.stop(0);
        assert_eq!(e.write_audit(), Some(WriteAudit::default()));
        // Positive control: even same-value data counts. A restart must
        // not hide it from the subsequent STOP counter.
        assert!(e.start(0, 0x50, false));
        assert!(e.write(0x12) && e.write(0x34) && e.write(0xff));
        assert_eq!(e.write_audit().unwrap().data_bytes, 1);
        assert!(e.start(0, 0x50, true));
        e.stop(0);
        assert_eq!(e.write_audit().unwrap().write_stops, 1);
    }

    fn write(e: &mut impl I2cTarget, dev: u8, bytes: &[u8]) {
        assert!(e.start(0, dev, false));
        for &b in bytes {
            assert!(e.write(b));
        }
        e.stop(0);
    }

    fn read(e: &mut impl I2cTarget, dev: u8, n: usize) -> Vec<u8> {
        assert!(e.start(0, dev, true));
        let v = (0..n).map(|i| e.read(i + 1 < n)).collect();
        e.stop(0);
        v
    }

    #[test]
    fn two_byte_address_random_and_sequential_reads() {
        // A 24C128's shape: 16 KiB, 64-byte pages.
        let mut e: Eeprom24<16384> = Eeprom24::new(0x50, 64, 0);
        let image: Vec<u8> = (0..16384u32).map(|i| (i * 7) as u8).collect();
        e.load(&image);
        assert!(!e.take_dirty(), "loading is not a guest write");
        // Random read at 0x3e80: write the address, restart, read.
        assert!(e.start(0, 0x50, false));
        assert!(e.write(0x3e) && e.write(0x80));
        assert!(e.start(0, 0x50, true), "repeated start");
        assert_eq!(e.read(true), image[0x3e80]);
        assert_eq!(e.read(false), image[0x3e81]);
        e.stop(0);
        // A current-address read carries on; the end wraps to 0.
        assert_eq!(read(&mut e, 0x50, 1), [image[0x3e82]]);
        write(&mut e, 0x50, &[0x3f, 0xff]);
        assert_eq!(read(&mut e, 0x50, 2), [image[0x3fff], image[0]]);
        assert!(!e.start(0, 0x51, false), "one device address only");
        assert!(!e.write(0), "and it ignores the bus after a NACK");
    }

    #[test]
    fn page_write_wraps_within_its_page() {
        let mut e: Eeprom24<16384> = Eeprom24::new(0x50, 64, 0xff);
        // Four bytes from 0x1a3e: two fit, two wrap to the page start 0x1a00.
        write(&mut e, 0x50, &[0x1a, 0x3e, 1, 2, 3, 4]);
        assert!(e.take_dirty());
        assert_eq!(&e.contents()[0x1a3e..0x1a40], &[1, 2]);
        assert_eq!(&e.contents()[0x1a00..0x1a02], &[3, 4]);
        assert_eq!(e.contents()[0x1a40], 0xff, "the next page untouched");
    }

    #[test]
    fn small_part_uses_device_address_as_block() {
        // A 24C08: 1 KiB, one address byte, blocks at 0x50-0x53, 16-byte pages.
        let mut e: Eeprom24<1024> = Eeprom24::new(0x50, 16, 0);
        write(&mut e, 0x52, &[0x10, 0xaa, 0xbb]);
        assert_eq!(&e.contents()[0x210..0x212], &[0xaa, 0xbb]);
        write(&mut e, 0x52, &[0x10]);
        assert_eq!(read(&mut e, 0x52, 2), [0xaa, 0xbb]);
        assert!(!e.start(0, 0x54, true));
    }
}
