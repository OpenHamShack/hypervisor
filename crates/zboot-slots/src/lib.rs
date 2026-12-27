//! Safe-layout cards use [`fixed`] and the in-repository zboot-safe loader.
//! [`slots`] preserves the historical single-volume ABI for inspection.
//! zboot's card slots for the Pi 400 and Pi 4 (the sibling kernel's
//! bsp/pi400/zboot): how a program is installed to
//! the card's boot partition as a trial, confirmed once it is healthy, and
//! rolled back if it never is. icom-hv installs itself with this, over the
//! network, as the sibling kernel does (kernel/src/pi400.rs,
//! `install_program` and `confirm_trial`), so an install from either writes
//! the same files in the same order and zboot, which does the rolling
//! back, cannot tell them apart.
//!
//! What was taken from zboot, as close to verbatim as compiles (fatfs's
//! lib.rs says why a copy rather than a path into the sibling kernel project):
//!
//! - `slots.rs`: the state records, the plan, `install`, `confirm`,
//!   `roll_back`. Dropped: zboot's own loader slots and the boot0
//!   conversion (`install_loader`, `queue_loader`, `prepare_boot0`,
//!   `switch_to_boot0`, `confirm_loader`, `with_kernel`), which only zboot
//!   may do and icom-hv never will. Added: `Sd::dir` and `Sd::space`, for a
//!   listing. Changed: `install` skips writing a file that already holds
//!   exactly the bytes it would write (`Sd::put` says why: a nearly full
//!   card). `plan`
//!   and `roll_back` are zboot's side of the trial; they are kept so the
//!   tests here can play zboot's next boot against what hv wrote.
//! - this file: the frame's constants (lib.rs's MAGIC, HEADER_LEN,
//!   MAX_LEN, `check_len`) and the hand-off record zboot leaves at 0x70020
//!   (`Handoff`, `Source`), unchanged.
#![no_std]

extern crate alloc;

pub mod slots;
pub mod fixed;
pub mod policy;

/// Where the kernel goes and is entered (zboot's LOAD_ADDR).
pub const LOAD_ADDR: usize = 0x8_0000;
/// Where zboot runs from; a program may be no longer than reaches it.
pub const LINK: usize = 0x400_0000;
/// Longest program: everything from LOAD_ADDR up to the loader.
pub const MAX_LEN: usize = LINK - LOAD_ADDR;

pub const MAGIC: [u8; 4] = *b"ZOS!";
/// Magic, length, CRC.
pub const HEADER_LEN: usize = 12;

/// Where the loader leaves [`Handoff`] for the program it boots: below
/// LOAD_ADDR, clear of the program's image, stacks and the firmware's
/// spin table.
pub const HANDOFF: usize = 0x7_0020;
pub const HANDOFF_LEN: usize = 24;
const HANDOFF_COOKIE: [u8; 8] = *b"NCP4HOFF";

/// How the program now running was booted, so it knows whether it is on
/// trial and must confirm ([`slots::Sd::confirm`] with `sequence`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handoff {
    pub source: Source,
    /// The state's sequence once the trial attempt was recorded; 0 unless
    /// `source` is Trial.
    pub sequence: u64,
}

impl Handoff {
    pub fn encode(&self) -> [u8; HANDOFF_LEN] {
        let mut b = [0; HANDOFF_LEN];
        b[..8].copy_from_slice(&HANDOFF_COOKIE);
        b[8] = match self.source {
            Source::Serial => 1,
            Source::Card => 2,
            Source::Trial => 3,
            Source::Network => 4,
            Source::Reset => 0,
            Source::Recovery => 5,
        };
        b[16..].copy_from_slice(&self.sequence.to_le_bytes());
        b
    }
    /// None for anything the loader did not write: the program may have
    /// been started some other way (tryboot, QEMU), with this memory
    /// holding whatever the firmware left.
    pub fn decode(b: &[u8; HANDOFF_LEN]) -> Option<Handoff> {
        if b[..8] != HANDOFF_COOKIE || b[9..16].iter().any(|&v| v != 0) {
            return None;
        }
        let source = match b[8] {
            1 => Source::Serial,
            2 => Source::Card,
            3 => Source::Trial,
            4 => Source::Network,
            5 => Source::Recovery,
            _ => return None,
        };
        let sequence = u64::from_le_bytes(b[16..].try_into().ok()?);
        Some(Handoff { source, sequence })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Serial,
    /// The card's program, confirmed (or from a card with no state).
    Card,
    /// The card's newly installed program, on trial.
    Trial,
    /// Nothing to enter: the board resets (after an install).
    Reset,
    /// From RAM, as Serial, but sent over the network: the image a running
    /// kernel left behind the netboot mailbox.
    Network,
    Recovery,
}

/// A length the loader will accept: something, and no more than fits
/// below the loader.
pub fn check_len(len: u32) -> Result<usize, &'static str> {
    let len = len as usize;
    if len == 0 || len > MAX_LEN { Err("bad length") } else { Ok(len) }
}
