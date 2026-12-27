//! A radio's removable SD card stored as a fixed-size FAT file on the Pi.
//! Only core 3 accesses the host card. SDHI waits for each block to be
//! flushed while the guest CPU runs, as a real SD host holds DAT0 low. No write-back
//! queue or whole-image replacement can lose an acknowledged block.
use core::{
    cell::{Cell, UnsafeCell},
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};
use fatfs::{BlockDevice, Error, Part, Volume, sector_file::SectorFile};

pub const PATH: &str = "radios/ic705.sd";

#[derive(Clone, Copy)]
pub enum Card {
    Ic705,
    Ic9700,
    Ic7610,
}
impl Card {
    pub const fn path(self) -> &'static str {
        match self {
            Self::Ic705 => PATH,
            Self::Ic9700 => "radios/ic9700.sd",
            Self::Ic7610 => crate::guest_sd::PATH,
        }
    }
}
pub const OPEN: u32 = 1;
pub const READ: u32 = 2;
pub const WRITE: u32 = 3;
const IDLE: u32 = 0;
const FILL: u32 = 1;
const REQUEST: u32 = 2;
const BUSY: u32 = 3;
const DONE: u32 = 4;

#[derive(Clone, Copy)]
pub struct Request {
    pub op: u32,
    pub card: Card,
    pub lba: u32,
    pub data: [u8; 512],
    /// OPEN: capacity, otherwise zero. Errors never acknowledge a write.
    pub result: Result<u32, Error>,
    pub read_only: bool,
}
impl Request {
    pub const fn new(op: u32, lba: u32) -> Self {
        Self {
            op,
            card: Card::Ic705,
            lba,
            data: [0; 512],
            result: Err(Error::Io),
            read_only: false,
        }
    }
}

pub struct Mailbox {
    state: AtomicU32,
    poisoned: AtomicBool,
    request: UnsafeCell<Request>,
}
// state gives one producer/consumer exclusive access to request; the Release
// publication of REQUEST and DONE pairs with Acquire before either reads it.
unsafe impl Sync for Mailbox {}
impl Mailbox {
    pub const fn new() -> Self {
        Self {
            state: AtomicU32::new(IDLE),
            poisoned: AtomicBool::new(false),
            request: UnsafeCell::new(Request::new(0, 0)),
        }
    }
    /// Publish one request. No buffer is borrowed by the worker's caller.
    pub fn begin(&self, request: Request) -> Result<(), Error> {
        if self.poisoned.load(Ordering::Acquire)
            || self
                .state
                .compare_exchange(IDLE, FILL, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
        {
            return Err(Error::Io);
        }
        unsafe {
            self.request.get().write(request);
        }
        self.state.store(REQUEST, Ordering::Release);
        Ok(())
    }
    /// Take a complete response once. Polling never waits for the worker.
    pub fn response(&self) -> Option<Request> {
        if self
            .state
            .compare_exchange(DONE, FILL, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return None;
        }
        let result = unsafe { self.request.get().read() };
        self.state.store(IDLE, Ordering::Release);
        Some(result)
    }
    /// An expired caller permanently stops new submissions. Its in-flight
    /// buffer remains the worker's until completion; it cannot be overwritten.
    pub fn poison(&self) {
        self.poisoned.store(true, Ordering::Release);
    }

    /// Blocking convenience for host tests. Guest SDHI uses begin/response.
    pub fn transact(
        &self,
        request: Request,
        mut expired: impl FnMut() -> bool,
    ) -> Result<Request, Error> {
        self.begin(request)?;
        loop {
            if let Some(result) = self.response() {
                return Ok(result);
            }
            if expired() {
                self.poison();
                return Err(Error::Io);
            }
            core::hint::spin_loop();
        }
    }
    /// Core 3, called each network loop even when no link is up.
    pub fn service(&self, work: impl FnOnce(&mut Request)) {
        if self
            .state
            .compare_exchange(REQUEST, BUSY, Ordering::Acquire, Ordering::Relaxed)
            .is_ok()
        {
            work(unsafe { &mut *self.request.get() });
            self.state.store(DONE, Ordering::Release);
        }
    }
}
/// One SDHI medium's outstanding operation. Cancellation may leave a host
/// write in flight; even an identical later LBA must not consume its ack.
pub struct Client {
    pending: Option<(u32, u32, u64)>,
    cancelled: bool,
}
impl Client {
    pub const fn new() -> Self {
        Self {
            pending: None,
            cancelled: false,
        }
    }
    pub fn cancel(&mut self) {
        if self.pending.is_some() {
            self.cancelled = true;
        }
    }
    pub fn poll(
        &mut self,
        mail: &Mailbox,
        request: Request,
        now: u64,
        timeout: u64,
    ) -> core::task::Poll<Result<Request, Error>> {
        use core::task::Poll;
        if let Some((op, lba, until)) = self.pending {
            if let Some(response) = mail.response() {
                self.pending = None;
                let cancelled = core::mem::replace(&mut self.cancelled, false);
                return Poll::Ready(if !cancelled && (op, lba) == (request.op, request.lba) {
                    Ok(response)
                } else {
                    Err(Error::Io)
                });
            }
            if now >= until {
                mail.poison();
                self.pending = None;
                return Poll::Ready(Err(Error::Io));
            }
            return Poll::Pending;
        }
        if let Err(e) = mail.begin(request) {
            return Poll::Ready(Err(e));
        }
        self.pending = Some((request.op, request.lba, now.saturating_add(timeout)));
        Poll::Pending
    }
}
pub static READY: AtomicBool = AtomicBool::new(false);
pub static IO: Mailbox = Mailbox::new();

/// A mapping, not a persistent borrow of the host card. Other core-3 jobs
/// may mount that card between requests, but must leave this file allocated.
// Retaining an allocation would stop the host's operation arena resetting
// between EEPROM saves. Keep up to 256 physical runs in fixed storage.
pub const MAX_RUNS: usize = 256;
pub struct Image {
    first: u64,
    count: u64,
    file: SectorFile<[(u64, u64); MAX_RUNS]>,
    journal_required: bool,
    read_only: bool,
    failed: Cell<bool>,
}
impl Image {
    pub fn open<D: BlockDevice>(dev: D) -> Result<Self, Error> {
        Self::open_at(dev, PATH, false)
    }
    fn open_at<D: BlockDevice>(dev: D, path: &str, journal_required: bool) -> Result<Self, Error> {
        let Volume::Fat(mut fs) = Volume::open_data(dev)? else {
            return Err(Error::Unsupported);
        };
        let file = fs.sector_file(path)?.into_fixed()?;
        let read_only = !file.writable() || (journal_required && !fs.device().dev.atomic_sector_writes());
        if file.sectors() > u32::MAX as u64 {
            return Err(Error::TooBig);
        }
        fs.device().dev.pin_mapping();
        let p = fs.into_device();
        Ok(Self {
            first: p.first,
            count: p.count,
            file,
            journal_required,
            read_only,
            failed: Cell::new(false),
        })
    }
    /// The worker selects only a known radio path, never a guest filename.
    pub fn open_card<D: BlockDevice>(mut dev: D, card: Card) -> Result<Self, Error> {
        if matches!(card, Card::Ic7610) {
            crate::guest_sd::ensure(&mut dev)?;
        }
        if matches!(card, Card::Ic9700) {
            // Never allocate or format on a plain/legacy/read-only medium.
            // An existing image can still be inspected read-only.
            if dev.atomic_sector_writes() {
                crate::guest_sd::ensure_at(&mut dev, card.path(), "radios/ic9700.sd.new",
                    *b"IC-9700    ", 0x9700)?;
            }
        }
        Self::open_at(dev, card.path(), matches!(card, Card::Ic9700))
    }
    pub fn blocks(&self) -> u32 {
        self.file.sectors() as u32
    }
    pub fn read_only(&self) -> bool {
        self.read_only
    }
    pub fn transfer<D: BlockDevice>(&self, dev: D, request: &mut Request) {
        let mut part = Part {
            dev,
            first: self.first,
            count: self.count,
        };
        if self.failed.get() {
            request.result = Err(Error::WriteLocked);
            return;
        }
        if request.lba >= self.blocks() {
            request.result = Err(Error::Io);
            return;
        }
        if request.op == WRITE && (self.read_only || (self.journal_required && !part.dev.atomic_sector_writes())) {
            request.result = Err(Error::ReadOnly);
            return;
        }
        request.result = match request.op {
            READ => self
                .file
                .read(&mut part, request.lba as u64, &mut request.data)
                .map(|()| 0),
            WRITE => self
                .file
                .write(&mut part, request.lba as u64, &request.data)
                .map(|()| 0),
            _ => Err(Error::Invalid),
        };
        // An ambiguous completion must not be followed by another operation
        // using stale FAT data, even if a caller remounts the outer volume.
        if matches!(request.result, Err(Error::Io | Error::Verify | Error::Corrupt | Error::WriteLocked | Error::JournalFull)) {
            self.failed.set(true);
            part.dev.poison();
        }
    }
}

#[cfg(test)]
#[path = "sdimage_tests.rs"]
mod tests;
