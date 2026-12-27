//! Offline board images in ICOMHV/: NAME.img and NAME.img.crc.
//! Sidecar: `IHV1 LENGTH CRC32 CODE_LENGTH\n` (decimal lengths, hex CRC,
//! the same CRC-32 as control-port install/put). CODE_LENGTH covers the
//! linked code length recorded in the v2 descriptor. It is zero
//! for radio images, whose code is checked by the build's linker.
//! All USB reads finish and validate before the card is opened to write.
//! Only the four fixed targets below exist; a sidecar cannot name a path.

use crate::{cardinstall, radios, stick};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use fatfs::{BlockDevice, Volume};
use zboot_slots::slots::{Image, Sd};

pub type Result<T> = core::result::Result<T, &'static str>;
pub const CODE_MAX: usize = cardstore::image::CODE_MAX;
pub const TARGETS: [Target; 4] = [
    Target::Picker,
    Target::Radio("ic7300"),
    Target::Radio("ic9700"),
    Target::Radio("ic705"),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Picker,
    Radio(&'static str),
}
impl Target {
    pub fn name(self) -> &'static str {
        match self {
            Self::Picker => "picker",
            Self::Radio(n) => n,
        }
    }
    pub fn path(self) -> alloc::string::String {
        alloc::format!("ICOMHV/{}.img", self.name())
    }
    pub fn card_path(self) -> Option<alloc::string::String> {
        match self {
            Self::Picker => None,
            Self::Radio(n) => Some(radios::image_path(n)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Checksum {
    pub len: usize,
    pub crc: u32,
    pub code: usize,
}
impl Checksum {
    pub fn parse(b: &[u8]) -> Result<Self> {
        if b.len() > 96 || !b.ends_with(b"\n") {
            return Err("incomplete checksum file");
        }
        let text = core::str::from_utf8(b).map_err(|_| "checksum is not text")?;
        let mut w = text.split_ascii_whitespace();
        if w.next() != Some("IHV1") {
            return Err("unknown checksum format");
        }
        let decimal = |s: Option<&str>| {
            s.filter(|s| !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit()))
                .and_then(|s| s.parse().ok())
                .ok_or("bad image length")
        };
        let len = decimal(w.next())?;
        let crc = w
            .next()
            .filter(|s| s.len() == 8)
            .and_then(|s| u32::from_str_radix(s, 16).ok())
            .ok_or("bad image CRC")?;
        let code = decimal(w.next())?;
        if w.next().is_some() || len == 0 {
            return Err("bad checksum fields");
        }
        Ok(Self { len, crc, code })
    }
    pub fn image(self) -> Image {
        Image {
            len: self.len as u32,
            crc: self.crc,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    New,
    Different,
    Same,
    Refused(&'static str),
}
impl Decision {
    pub fn text(self) -> &'static str {
        match self {
            Self::New => "new",
            Self::Different => "different",
            Self::Same => "same",
            Self::Refused(s) => s,
        }
    }
    pub fn allowed(self) -> bool {
        matches!(self, Self::New | Self::Different)
    }
}

pub fn decide(t: Target, c: Checksum, current: Option<Image>, free: u64) -> Decision {
    if c.len == 0 || c.len > radios::IMAGE_MAX {
        return Decision::Refused("image too big");
    }
    if t == Target::Picker && (c.code == 0 || c.code > CODE_MAX) {
        return Decision::Refused("picker code too big");
    }
    if current == Some(c.image()) {
        return Decision::Same;
    }
    // Exactly put's reservation: fresh clusters before freeing the old image.
    if free < c.len as u64 + (64 << 10) {
        return Decision::Refused("no card space");
    }
    if current.is_some() {
        Decision::Different
    } else {
        Decision::New
    }
}

fn checksum<D: BlockDevice>(v: &mut Volume<D>, t: Target) -> Result<Checksum> {
    let mut b = [0u8; 96];
    let n = stick::read_file(v, &alloc::format!("{}.crc", t.path()), &mut b)
        .map_err(|_| "missing or unreadable checksum")?;
    Checksum::parse(&b[..n])
}

fn validate(t: Target, c: Checksum, b: &[u8]) -> Result<()> {
    if b.len() != c.len {
        return Err("image length mismatch");
    }
    if fatfs::crc::crc32(b) != c.crc {
        return Err("image CRC mismatch");
    }
    let layout = cardstore::image::validate(b, cardstore::image::FLASH)?;
    if t == Target::Picker && (c.code == 0 || c.code > CODE_MAX || c.code != layout.code) {
        return Err("picker code length mismatch");
    }
    Ok(())
}

/// Re-read both sidecar and image, checking against the offer the user
/// confirmed. A removal, replacement or half-copy can never reach apply.
pub fn read<D: BlockDevice>(
    v: &mut Volume<D>,
    t: Target,
    expected: Checksum,
    out: &mut [u8],
    mut progress: impl FnMut(usize, usize),
) -> Result<usize> {
    if checksum(v, t)? != expected {
        return Err("stick image changed; reopen Install");
    }
    let e = v.stat(&t.path()).map_err(fatfs::Error::describe)?;
    if e.dir || e.size != expected.len as u64 {
        return Err("image length mismatch");
    }
    if expected.len > out.len() || expected.len > radios::IMAGE_MAX {
        return Err("image too big");
    }
    if t == Target::Picker && (expected.code == 0 || expected.code > CODE_MAX) {
        return Err("picker code too big");
    }
    let mut at = 0;
    progress(0, expected.len);
    while at < expected.len {
        let end = (at + (1 << 20)).min(expected.len);
        let n = v
            .read_at(&t.path(), at as u64, &mut out[at..end])
            .map_err(fatfs::Error::describe)?;
        if n != end - at {
            return Err("image read short");
        }
        at = end;
        progress(at, expected.len);
    }
    validate(t, expected, &out[..at])?;
    Ok(at)
}

fn current(dev: &mut dyn BlockDevice, t: Target) -> Result<(Option<Image>, u64)> {
    if t==Target::Picker
        && let Some(s)=cardinstall::state(&mut *dev)? {
        let free=if fatfs::layout::Layout::read(&mut *dev).is_ok(){u64::MAX}else{Sd::open(&mut *dev)?.space()?.1};
        return Ok((Some(s.current),free));
    }
    let mut volume=Volume::open_data(dev).map_err(fatfs::Error::describe)?;
    let free=volume.free().map_err(fatfs::Error::describe)?;
    let image=match t.card_path(){
        None=>None,
        Some(p)=>match volume.read(&p,radios::IMAGE_MAX){Ok(b)=>Some(Image{len:b.len()as u32,crc:fatfs::crc::crc32(&b)}),Err(fatfs::Error::NotFound)=>None,Err(e)=>return Err(e.describe())},
    };
    Ok((image, free))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offer {
    pub present: bool,
    pub size: u64,
    pub checksum: Option<Checksum>,
    pub decision: Decision,
}
impl Offer {
    pub const EMPTY: Self = Self {
        present: false,
        size: 0,
        checksum: None,
        decision: Decision::Refused("missing"),
    };
}

/// Catalogue four fixed image names, including invalid offers and why they
/// are refused. USB errors are displayed, never silently installed.
pub fn scan<S: BlockDevice>(
    v: &mut Volume<S>,
    dev: &mut dyn BlockDevice,
    out: &mut [u8],
) -> [Offer; 4] {
    core::array::from_fn(|i| {
        let t = TARGETS[i];
        let file = v.stat(&t.path());
        let side = v.stat(&alloc::format!("{}.crc", t.path()));
        if matches!(file, Err(fatfs::Error::NotFound))
            && matches!(side, Err(fatfs::Error::NotFound))
        {
            return Offer::EMPTY;
        }
        let mut offer = Offer {
            present: true,
            size: file.as_ref().map_or(0, |e| e.size),
            ..Offer::EMPTY
        };
        let r = (|| {
            let c = checksum(v, t)?;
            offer.checksum = Some(c);
            read(v, t, c, out, |_, _| {})?;
            let (old, free) = current(&mut *dev, t)?;
            Ok(decide(t, c, old, free))
        })();
        offer.decision = r.unwrap_or_else(Decision::Refused);
        offer
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Applied {
    Same,
    Radio,
    Picker,
}
/// The only card write dispatch: identical to the control port's verbs.
/// The data is checked again before even a directory can be changed.
pub fn apply(dev: &mut dyn BlockDevice, t: Target, c: Checksum, b: &[u8]) -> Result<Applied> {
    validate(t, c, b)?;
    let (old, free) = current(&mut *dev, t)?;
    match decide(t, c, old, free) {
        Decision::Same => return Ok(Applied::Same),
        Decision::Refused(why) => return Err(why),
        _ => {}
    }
    match t {
        Target::Picker => {
            cardinstall::install(dev, b)?;
            Ok(Applied::Picker)
        }
        Target::Radio(n) => {
            radios::put(dev, n, b)?;
            Ok(Applied::Radio)
        }
    }
}

// Fixed atomic words keep the offer snapshots race-free across the cores.
// Only core 3 publishes. Errors use indices into a static vocabulary.
const ERRORS: &[&str] = &[
    "card or stick unreadable",
    "missing",
    "missing or unreadable checksum",
    "incomplete checksum file",
    "unknown checksum format",
    "bad image length",
    "bad image CRC",
    "bad checksum fields",
    "image length mismatch",
    "image CRC mismatch",
    "image too big",
    "picker code too big",
    "picker payload missing",
    "picker code length mismatch",
    "no card space",
];
pub static RESCAN: AtomicBool = AtomicBool::new(true);
pub static LOCAL_READY: AtomicBool = AtomicBool::new(false);
/// A drawn picker is locally usable even when DHCP never answers.
pub fn trial_address(network: bool) -> bool {
    network || LOCAL_READY.load(Ordering::Acquire)
}
pub static JOB: AtomicU64 = AtomicU64::new(0);
static REVISION: AtomicU32 = AtomicU32::new(0);
static OFFERS: [AtomicOffer; 4] = [const { AtomicOffer::new() }; 4];
struct AtomicOffer {
    present: AtomicBool,
    size: AtomicU64,
    len: AtomicU64,
    crc: AtomicU32,
    code: AtomicU64,
    decision: AtomicU32,
    error: AtomicU32,
}
impl AtomicOffer {
    const fn new() -> Self {
        Self {
            present: AtomicBool::new(false),
            size: AtomicU64::new(0),
            len: AtomicU64::new(0),
            crc: AtomicU32::new(0),
            code: AtomicU64::new(0),
            decision: AtomicU32::new(0),
            error: AtomicU32::new(0),
        }
    }
}
pub fn publish(offers: [Offer; 4]) {
    REVISION.fetch_add(1, Ordering::AcqRel);
    for (a, o) in OFFERS.iter().zip(offers) {
        a.present.store(o.present, Ordering::Relaxed);
        a.size.store(o.size, Ordering::Relaxed);
        let c = o.checksum.unwrap_or(Checksum {
            len: 0,
            crc: 0,
            code: 0,
        });
        a.len.store(c.len as u64, Ordering::Relaxed);
        a.crc.store(c.crc, Ordering::Relaxed);
        a.code.store(c.code as u64, Ordering::Relaxed);
        let (d, e) = match o.decision {
            Decision::New => (1, ""),
            Decision::Different => (2, ""),
            Decision::Same => (3, ""),
            Decision::Refused(e) => (0, e),
        };
        a.error.store(
            ERRORS.iter().position(|x| *x == e).unwrap_or(0) as u32,
            Ordering::Relaxed,
        );
        a.decision.store(d, Ordering::Relaxed);
    }
    REVISION.fetch_add(1, Ordering::Release);
}
pub fn offers() -> (u32, [Offer; 4]) {
    loop {
        let rev = REVISION.load(Ordering::Acquire);
        if rev & 1 != 0 {
            core::hint::spin_loop();
            continue;
        }
        let out = core::array::from_fn(|i| {
            let a = &OFFERS[i];
            let len = a.len.load(Ordering::Relaxed) as usize;
            let error = a.error.load(Ordering::Relaxed) as usize;
            let decision = match a.decision.load(Ordering::Relaxed) {
                1 => Decision::New,
                2 => Decision::Different,
                3 => Decision::Same,
                _ => Decision::Refused(ERRORS.get(error).copied().unwrap_or(ERRORS[0])),
            };
            Offer {
                present: a.present.load(Ordering::Relaxed),
                size: a.size.load(Ordering::Relaxed),
                checksum: (len != 0).then_some(Checksum {
                    len,
                    crc: a.crc.load(Ordering::Relaxed),
                    code: a.code.load(Ordering::Relaxed) as usize,
                }),
                decision,
            }
        });
        core::sync::atomic::fence(Ordering::Acquire);
        if REVISION.load(Ordering::Acquire) == rev {
            return (rev, out);
        }
    }
}

pub const IDLE: u32 = 0;
pub const SCANNING: u32 = 1;
pub const READING: u32 = 2;
pub const WRITING: u32 = 3;
pub const RESTARTING: u32 = 4;
pub static PHASE: AtomicU32 = AtomicU32::new(IDLE);
pub static PERCENT: AtomicU32 = AtomicU32::new(0);
