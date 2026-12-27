//! Opt-in register tap for the companion chips' own firmware (feature
//! `regcat`): every peripheral write and every peripheral read the chip's
//! interpreter makes, as it makes it, handed to one host-installed sink.
//!
//! Why a global sink rather than a field on each Hardware: the chip models
//! are snapshot-derived structs that run inside hv on the radio, and a
//! catalogue run is a host-only diagnostic. A field would have to be carried
//! through every snapshot version and every Clone for nothing; a function
//! pointer behind a feature costs a default build nothing at all, and the
//! models stay byte-identical when the feature is off.
//!
//! The tap sees accesses at the point where the model has already decided
//! the address is not RAM/ROM, so a catalogue lists peripheral registers, not
//! the firmware's variables. Reads are passed on too: the sink decides what
//! to keep (catalogues keep the first read per register, not polling).
//! Nothing here alters what the model returns or stores.

/// The interpreters the tap covers. Discriminants are the CSV `chip` column.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Chip { Sub = 0, Front = 1, NiosSystem = 2, NiosDsp = 3 }

#[derive(Clone, Copy, Debug)]
pub struct Access {
    pub chip: Chip,
    /// The chip's own clock where the model has one (SUB: 48 MHz ticks,
    /// front: model ns); for the Nios cores, instructions executed.
    pub time: u64,
    /// Instructions this chip has executed through the tap (all chips).
    pub step: u64,
    pub pc: u32,
    pub address: u32,
    pub size: u8,
    pub value: u32,
    pub write: bool,
}

pub type Sink = fn(&Access);

#[cfg(feature = "regcat")]
mod imp {
    use super::{Access, Chip, Sink};
    use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering::Relaxed};
    static SINK: AtomicUsize = AtomicUsize::new(0);
    static MUTE: AtomicU32 = AtomicU32::new(0);
    static PC: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
    static STEP: [AtomicU64; 4] = [const { AtomicU64::new(0) }; 4];
    pub fn install(sink: Option<Sink>) { SINK.store(sink.map_or(0, |f| f as usize), Relaxed); }
    #[inline]
    pub fn instruction(chip: Chip, pc: u32) {
        PC[chip as usize].store(pc, Relaxed);
        STEP[chip as usize].fetch_add(1, Relaxed);
    }
    pub fn steps(chip: Chip) -> u64 { STEP[chip as usize].load(Relaxed) }
    #[inline]
    pub fn record(chip: Chip, time: u64, address: u32, size: u8, value: u32, write: bool) {
        let f = SINK.load(Relaxed);
        if f == 0 || MUTE.load(Relaxed) != 0 { return; }
        // SAFETY: only `install` stores here, and only a `Sink` or zero.
        let f: Sink = unsafe { core::mem::transmute::<usize, Sink>(f) };
        let i = chip as usize;
        f(&Access { chip, time: if time == u64::MAX { STEP[i].load(Relaxed) } else { time },
            step: STEP[i].load(Relaxed), pc: PC[i].load(Relaxed), address, size, value, write });
    }
    pub fn mute(on: bool) { if on { MUTE.fetch_add(1, Relaxed); } else { MUTE.fetch_sub(1, Relaxed); } }
}

#[cfg(not(feature = "regcat"))]
mod imp {
    use super::{Chip, Sink};
    pub fn install(_: Option<Sink>) {}
    #[inline(always)]
    pub fn instruction(_: Chip, _: u32) {}
    pub fn steps(_: Chip) -> u64 { 0 }
    #[inline(always)]
    pub fn record(_: Chip, _: u64, _: u32, _: u8, _: u32, _: bool) {}
    pub fn mute(_: bool) {}
}

/// Install (or with None remove) the process-wide sink.
pub use imp::install;
/// Note the pc of the instruction about to execute on `chip`.
pub use imp::instruction;
/// Instructions noted for `chip` so far.
pub use imp::steps;
/// One peripheral access. `time == u64::MAX` means "use the step count".
pub use imp::record;
/// Suppress recording while the host runs scratch copies of a chip (the
/// front panel's pixel-to-raw search executes firmware on a clone).
pub use imp::mute;
