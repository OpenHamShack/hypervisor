//! USB mass storage: SCSI commands over Bulk-Only Transport, which every
//! USB stick and card reader speaks (class 8, subclass 6 "SCSI
//! transparent", protocol 0x50 "bulk only"). For the USB stick of
//! firmware files on the Pi 4 (host/net usb3.rs), and the identified boot
//! stick. Import adapters refuse writes; the boot adapter uses [`Io`].
//!
//! Ported from the sibling kernel's kernel (same owner), which runs it
//! over DWC2 on the Zero: the command set, the
//! retries and the recovery are its, cut down to reading. What changed is
//! the transport: there the class driver ran each stage through the
//! kernel's host-controller contract; here the three stages go through
//! [`Transport`], which hv's network core implements over the VL805's
//! bulk endpoints (xhci.rs `bulk`) and the tests implement over a model
//! disk.
//!
//! Each command is three stages on the two bulk pipes (USB Mass Storage
//! Class Bulk-Only Transport 1.0, 5): a 31-byte Command Block Wrapper
//! out, the data in, and a 13-byte Command Status Wrapper back carrying
//! the command's tag. Recovery is the specification's (5.3, 6.6): a
//! stalled data stage has its halt cleared and the status is still read;
//! anything that leaves the two sides out of step - a status that is not
//! one, a wrong tag, a phase error, a transfer that fails - gets the
//! class's Bulk-Only Mass Storage Reset and both pipes' halts cleared,
//! and the command is tried again. A failed command's reason is read
//! with REQUEST SENSE.

use crate::xhci::Error;

/// The three stages' transfers, and the class's recovery requests.
pub trait Transport {
    /// One bulk OUT transfer of all of `data`.
    fn bulk_out(&mut self, data: &[u8]) -> Result<usize, Error>;
    /// One bulk IN transfer of up to `buf.len()` bytes: what came.
    fn bulk_in(&mut self, buf: &mut [u8]) -> Result<usize, Error>;
    /// CLEAR_FEATURE(ENDPOINT_HALT) to the device's IN or OUT endpoint,
    /// and the host's own side of the halt reset.
    fn clear_halt(&mut self, input: bool) -> Result<(), Error>;
    /// The class's Bulk-Only Mass Storage Reset (5.3.4), on endpoint 0.
    fn mass_storage_reset(&mut self) -> Result<(), Error>;
    /// Get Max LUN (3.2): the highest logical unit; 0 if refused.
    fn max_lun(&mut self) -> u8;
    fn delay_us(&mut self, us: u64);
}

/// Why a command did not work.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    NoMedium,
    /// The device answered with CHECK CONDITION: its sense.
    Failed { key: u8, asc: u8, ascq: u8 },
    /// The transfers did not complete as the transport says they must.
    Transport,
    Timeout,
    /// Not a disk of 512-byte sectors.
    Unsupported,
    WriteLocked,
}

impl Fault {
    pub fn describe(self) -> &'static str {
        match self {
            Fault::NoMedium => "no medium in the reader",
            Fault::Failed { .. } => "the stick refused the command",
            Fault::Transport => "USB transport error",
            Fault::Timeout => "the stick stopped answering",
            Fault::Unsupported => "not a disk of 512-byte sectors",
            Fault::WriteLocked => "USB writes disabled until reboot",
        }
    }
}

/// The most one READ moves: the xHCI's one bulk buffer, so one TRB.
pub const MAX_TRANSFER: usize = crate::xhci::BULK_BYTES;
pub const SECTOR: usize = 512;
/// TEST UNIT READY is retried this long: a stick can take seconds after
/// power to have its flash ready, answering NOT READY meanwhile.
const READY_US: u64 = 8_000_000;
const CBW_SIGNATURE: &[u8; 4] = b"USBC";
const CSW_SIGNATURE: &[u8; 4] = b"USBS";

/// A Bulk-Only stick, once started: what it said it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bot {
    tag: u32,
    pub lun: u8,
    pub blocks: u64,
    pub vendor: [u8; 8],
    pub product: [u8; 16],
    /// Bulk-Only Mass Storage Resets sent, for the log.
    pub resets: u32,
}

enum Status {
    Passed(usize),
    Failed,
}

/// Persistent card I/O policy, separate from discovery retries. Retain until
/// reboot, including across FAT remounts. Reads remain useful for diagnostics;
/// any failed operation blocks all later writes and cache commands.
#[derive(Default)]
pub struct Io {
    locked: bool,
}
impl Io {
    pub const fn new() -> Self { Self { locked: false } }
    pub fn locked(&self) -> bool { self.locked }
    pub fn read(&mut self, bot: &mut Bot, t: &mut impl Transport, lba: u64, b: &mut [u8]) -> Result<(), Fault> {
        let result = bot.read_once(t, lba, b);
        self.locked |= result.is_err();
        result
    }
    pub fn write(&mut self, bot: &mut Bot, t: &mut impl Transport, lba: u64, b: &[u8]) -> Result<(), Fault> {
        if self.locked { return Err(Fault::WriteLocked); }
        let result = bot.write(t, lba, b);
        self.locked |= result.is_err();
        result
    }
    pub fn flush(&mut self, bot: &mut Bot, t: &mut impl Transport) -> Result<(), Fault> {
        if self.locked { return Err(Fault::WriteLocked); }
        let result = bot.synchronize(t);
        self.locked |= result.is_err();
        result
    }
}

impl Bot {
    /// Find the unit with a medium in it (a card reader has several),
    /// and read what it is and how large.
    pub fn start(t: &mut impl Transport) -> Result<Bot, Fault> {
        let luns = t.max_lun().min(15) + 1;
        let mut last = Fault::NoMedium;
        for lun in 0..luns {
            let mut b = Bot { tag: 0, lun, blocks: 0, vendor: [b' '; 8], product: [b' '; 16], resets: 0 };
            match b.start_lun(t) {
                Ok(()) => return Ok(b),
                Err(e) => last = e,
            }
        }
        Err(last)
    }

    fn start_lun(&mut self, t: &mut impl Transport) -> Result<(), Fault> {
        let mut inquiry = [0u8; 36];
        let n = self.retrying(t, 3, |b, t| b.command(t, &[0x12, 0, 0, 0, 36, 0], Some(&mut inquiry)))?;
        // Peripheral device type 0: a direct-access block device.
        if n < 5 || inquiry[0] & 0x1F != 0 {
            return Err(Fault::Unsupported);
        }
        if n >= 32 {
            self.vendor.copy_from_slice(&inquiry[8..16]);
            self.product.copy_from_slice(&inquiry[16..32]);
        }
        self.ready(t)?;
        self.capacity(t)
    }

    /// TEST UNIT READY until it passes: UNIT ATTENTION (key 6) after
    /// power and NOT READY (key 2) while it starts are expected.
    fn ready(&mut self, t: &mut impl Transport) -> Result<(), Fault> {
        let mut waited = 0;
        let mut no_medium = 0;
        loop {
            match self.command(&mut Dyn(&mut *t), &[0, 0, 0, 0, 0, 0], None) {
                Ok(_) => return Ok(()),
                Err(Fault::Failed { asc: 0x3A, .. }) => {
                    no_medium += 1;
                    if no_medium >= 3 {
                        return Err(Fault::NoMedium);
                    }
                }
                Err(Fault::Failed { key: 2 | 6, .. } | Fault::Transport | Fault::Timeout) => {}
                Err(e) => return Err(e),
            }
            if waited >= READY_US {
                return Err(Fault::Timeout);
            }
            t.delay_us(100_000);
            waited += 100_000;
        }
    }

    /// READ CAPACITY (10), and (16) for a disk past 2 TB.
    fn capacity(&mut self, t: &mut impl Transport) -> Result<(), Fault> {
        let mut c = [0u8; 8];
        self.retrying(t, 4, |b, t| b.command(t, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], Some(&mut c)))?;
        let last = u32::from_be_bytes([c[0], c[1], c[2], c[3]]) as u64;
        let mut size = u32::from_be_bytes([c[4], c[5], c[6], c[7]]);
        let mut blocks = last + 1;
        if last == 0xFFFF_FFFF {
            let mut c = [0u8; 32];
            let cb = [0x9E, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32, 0, 0];
            self.retrying(t, 4, |b, t| b.command(t, &cb, Some(&mut c)))?;
            blocks = u64::from_be_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]).wrapping_add(1);
            size = u32::from_be_bytes([c[8], c[9], c[10], c[11]]);
        }
        if size as usize != SECTOR || blocks == 0 {
            return Err(Fault::Unsupported);
        }
        self.blocks = blocks;
        Ok(())
    }

    /// Read whole sectors from `lba` into `buf`: READ (10), or READ (16)
    /// past 2 TB, at most [`MAX_TRANSFER`] a command, each retried.
    pub fn read(&mut self, t: &mut impl Transport, lba: u64, buf: &mut [u8]) -> Result<(), Fault> {
        self.read_impl(t,lba,buf,true)
    }
    /// Boot-card policy treats the first read error as sticky, without retries.
    pub fn read_once(&mut self,t:&mut impl Transport,lba:u64,buf:&mut[u8])->Result<(),Fault>{self.read_impl(t,lba,buf,false)}
    fn read_impl(&mut self, t: &mut impl Transport, lba: u64, buf: &mut [u8], retry:bool) -> Result<(), Fault> {
        if !buf.len().is_multiple_of(SECTOR) {
            return Err(Fault::Unsupported);
        }
        let count = (buf.len() / SECTOR) as u64;
        if lba.checked_add(count).is_none_or(|end| end > self.blocks) {
            return Err(Fault::Failed { key: 5, asc: 0x21, ascq: 0 }); // LBA out of range
        }
        let mut done = 0;
        while done < buf.len() {
            let n = (buf.len() - done).min(MAX_TRANSFER);
            let at = lba + (done / SECTOR) as u64;
            let blocks = (n / SECTOR) as u32;
            let mut cb = [0u8; 16];
            let len = if at + blocks as u64 <= u32::MAX as u64 {
                cb[0] = 0x28;
                cb[2..6].copy_from_slice(&(at as u32).to_be_bytes());
                cb[7..9].copy_from_slice(&(blocks as u16).to_be_bytes());
                10
            } else {
                cb[0] = 0x88;
                cb[2..10].copy_from_slice(&at.to_be_bytes());
                cb[10..14].copy_from_slice(&blocks.to_be_bytes());
                16
            };
            let part = &mut buf[done..done + n];
            let got = if retry {self.retrying(t, 4, |b, t| b.command(t, &cb[..len], Some(&mut *part)))?}
                else {self.command(&mut Dyn(t),&cb[..len],Some(&mut *part))?};
            if got != n {
                return Err(Fault::Transport);
            }
            done += n;
        }
        Ok(())
    }

    /// Writes are only exposed to the explicitly identified boot stick. No
    /// write retry: any ambiguous result must latch the card wrapper off.
    pub fn write(&mut self, t: &mut impl Transport, lba:u64, data:&[u8]) -> Result<(),Fault> {
        if !data.len().is_multiple_of(SECTOR) || lba.checked_add((data.len()/SECTOR) as u64).is_none_or(|n|n>self.blocks) {return Err(Fault::Unsupported);}
        for (i,part) in data.chunks(MAX_TRANSFER).enumerate() {
            let at=lba+(i*MAX_TRANSFER/SECTOR) as u64;let count=(part.len()/SECTOR) as u32;
            let mut cb=[0;16];let n=if at+count as u64<=u32::MAX as u64 {
                cb[0]=0x2a;cb[2..6].copy_from_slice(&(at as u32).to_be_bytes());cb[7..9].copy_from_slice(&(count as u16).to_be_bytes());10
            }else{cb[0]=0x8a;cb[2..10].copy_from_slice(&at.to_be_bytes());cb[10..14].copy_from_slice(&count.to_be_bytes());16};
            match self.transport_io(&mut Dyn(t),&cb[..n],None,Some(part))? {
                Status::Passed(n) if n==part.len()=>{},_=>return Err(Fault::Transport),
            }
        }Ok(())
    }
    /// Never acknowledge a durable journal/marker using a volatile USB cache.
    pub fn synchronize(&mut self,t:&mut impl Transport)->Result<(),Fault> {
        self.command(&mut Dyn(t),&[0x35,0,0,0,0,0,0,0,0,0],None).map(|_|())
    }

    fn retrying(&mut self, t: &mut impl Transport, tries: u32, mut f: impl FnMut(&mut Self, &mut dyn TransportDyn) -> Result<usize, Fault>) -> Result<usize, Fault> {
        let mut k = 0;
        loop {
            match f(self, &mut Dyn(&mut *t)) {
                Ok(n) => return Ok(n),
                Err(e @ (Fault::NoMedium | Fault::Unsupported)) => return Err(e),
                // ILLEGAL REQUEST will not change on a retry.
                Err(e @ Fault::Failed { key: 5, .. }) => return Err(e),
                Err(e) if k + 1 >= tries => return Err(e),
                Err(_) => k += 1,
            }
            t.delay_us(50_000);
        }
    }

    /// One command, and its sense if it failed.
    fn command(&mut self, t: &mut dyn TransportDyn, cb: &[u8], data: Option<&mut [u8]>) -> Result<usize, Fault> {
        match self.transport(t, cb, data)? {
            Status::Passed(n) => Ok(n),
            Status::Failed => {
                let mut sense = [0u8; 18];
                match self.transport(t, &[0x03, 0, 0, 0, 18, 0], Some(&mut sense))? {
                    Status::Passed(n) if n >= 14 => Err(Fault::Failed { key: sense[2] & 0x0F, asc: sense[12], ascq: sense[13] }),
                    _ => Err(Fault::Failed { key: 0, asc: 0, ascq: 0 }),
                }
            }
        }
    }

    /// The three stages (5.1-5.3); the bytes the data stage moved.
    fn transport(&mut self, t: &mut dyn TransportDyn, cb: &[u8], data: Option<&mut [u8]>) -> Result<Status, Fault> {
        self.transport_io(t,cb,data,None)
    }
    fn transport_io(&mut self,t:&mut dyn TransportDyn,cb:&[u8],data:Option<&mut [u8]>,output:Option<&[u8]>) -> Result<Status,Fault> {
        self.tag = self.tag.wrapping_add(1);
        let tag = self.tag;
        let len = output.map_or_else(||data.as_ref().map_or(0, |d| d.len()),|b|b.len());
        let mut cbw = [0u8; 31];
        cbw[..4].copy_from_slice(CBW_SIGNATURE);
        cbw[4..8].copy_from_slice(&tag.to_le_bytes());
        cbw[8..12].copy_from_slice(&(len as u32).to_le_bytes());
        cbw[12] = if len > 0 && output.is_none() { 0x80 } else { 0 };
        cbw[13] = self.lun;
        cbw[14] = cb.len() as u8;
        cbw[15..15 + cb.len()].copy_from_slice(cb);
        match t.out(&cbw) {
            Ok(31) => {},
            Ok(_) => return Err(self.recover(t, Error::Transaction)),
            Err(e) => return Err(self.recover(t, e)),
        }
        let mut moved = 0;
        if let Some(bytes)=output {
            match t.out(bytes) {
                Ok(n) if n==bytes.len()=>moved=n,
                Ok(_)=>return Err(self.recover(t,Error::Transaction)),
                Err(Error::Stall)=>{if t.halt(false).is_err(){return Err(self.recover(t,Error::Stall));}},
                Err(e)=>return Err(self.recover(t,e)),
            }
        }
        if let Some(b) = data {
            match t.inp(b) {
                // A device with nothing to send may answer the data stage
                // with its status at once (6.7.2's case 4 seen in the
                // field): a 13-byte "data" that is this command's CSW.
                Ok(13) if len != 13 && csw_for(b, tag) => {
                    return status_of(b, 0, len).ok_or_else(|| self.recover(t, Error::Transaction));
                }
                Ok(n) => moved = n,
                Err(Error::Stall) => {
                    if t.halt(true).is_err() {
                        return Err(self.recover(t, Error::Stall));
                    }
                }
                Err(e) => return Err(self.recover(t, e)),
            }
        }
        let mut csw = [0u8; 13];
        let mut got = t.inp(&mut csw);
        if let Err(Error::Stall) = got {
            // 6.7.2: a stall on the status is cleared and the status read
            // again, once.
            if t.halt(true).is_err() {
                return Err(self.recover(t, Error::Stall));
            }
            got = t.inp(&mut csw);
        }
        match got {
            Ok(13) if csw_for(&csw, tag) => status_of(&csw, moved, len).ok_or_else(|| self.recover(t, Error::Transaction)),
            Ok(_) => Err(self.recover(t, Error::Transaction)),
            Err(e) => Err(self.recover(t, e)),
        }
    }

    /// Reset recovery (5.3.4): the class reset, then both halts cleared.
    fn recover(&mut self, t: &mut dyn TransportDyn, e: Error) -> Fault {
        self.resets += 1;
        let _ = t.reset();
        let _ = t.halt(true);
        let _ = t.halt(false);
        match e {
            Error::Timeout(_) => Fault::Timeout,
            _ => Fault::Transport,
        }
    }

    /// The vendor and product, trimmed, for the log.
    pub fn name(&self, out: &mut [u8; 25]) -> usize {
        let mut n = 0;
        for part in [&self.vendor[..], &self.product[..]] {
            let s = trim(part);
            if s.is_empty() {
                continue;
            }
            if n > 0 {
                out[n] = b' ';
                n += 1;
            }
            for &c in s {
                out[n] = if (0x20..0x7f).contains(&c) { c } else { b'?' };
                n += 1;
            }
        }
        n
    }
}

fn trim(b: &[u8]) -> &[u8] {
    let start = b.iter().position(|&c| c != b' ' && c != 0).unwrap_or(b.len());
    let end = b.iter().rposition(|&c| c != b' ' && c != 0).map_or(start, |e| e + 1);
    &b[start..end]
}

fn csw_for(b: &[u8], tag: u32) -> bool {
    b.len() >= 13 && &b[..4] == CSW_SIGNATURE && u32::from_le_bytes([b[4], b[5], b[6], b[7]]) == tag
}

/// The CSW's verdict (5.2): 0 passed, 1 failed; 2 (phase error) is a
/// transport fault. The bytes moved, trusting the residue only as far as
/// what the data stage itself said.
fn status_of(csw: &[u8], moved: usize, len: usize) -> Option<Status> {
    let residue = u32::from_le_bytes([csw[8], csw[9], csw[10], csw[11]]) as usize;
    if residue > len || moved > len { return None; }
    match csw[12] {
        0 => Some(Status::Passed(moved.min(len.saturating_sub(residue)))),
        1 => Some(Status::Failed),
        _ => None,
    }
}

/// [`Transport`] as a trait object, so the stages above are compiled once
/// rather than per closure.
trait TransportDyn {
    fn out(&mut self, d: &[u8]) -> Result<usize, Error>;
    fn inp(&mut self, b: &mut [u8]) -> Result<usize, Error>;
    fn halt(&mut self, input: bool) -> Result<(), Error>;
    fn reset(&mut self) -> Result<(), Error>;
}

struct Dyn<'a, T: Transport>(&'a mut T);

impl<T: Transport> TransportDyn for Dyn<'_, T> {
    fn out(&mut self, d: &[u8]) -> Result<usize, Error> {
        self.0.bulk_out(d)
    }
    fn inp(&mut self, b: &mut [u8]) -> Result<usize, Error> {
        self.0.bulk_in(b)
    }
    fn halt(&mut self, input: bool) -> Result<(), Error> {
        self.0.clear_halt(input)
    }
    fn reset(&mut self) -> Result<(), Error> {
        self.0.mass_storage_reset()
    }
}
