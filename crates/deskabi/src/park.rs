//! The park's side of the contract: what hv hands back to the sibling kernel's
//! park in a register, and the kernel's limits for waiting on it.
//! notes/deskabi.md, "hv's entry and exit", is the whole contract; these
//! are the numbers both sides must compile from one definition.
//!
//! The park enters hv at the slot's base with x0 = the slot's base and
//! x1 = its re-entry address. hv branches back to x1 with x0 = the slot's
//! base and x1 = one of [`exit`]. The park then writes its own
//! acknowledgement word; until the kernel reads it, the slot's memory is
//! still hv's (its last instructions run from there).

/// hv's exit code, in x1 at the park's re-entry.
pub mod exit {
    /// Stopped cleanly: the window says Parked.
    pub const PARKED: u64 = 0;
    /// Gave up: the window says Faulted, and `fault_kind` why.
    pub const FAULTED: u64 = 1;
    /// Refused at its first instructions, storing nothing (the window
    /// still says Loading, `hv_abi` 0): the image is not at the address it
    /// was linked for (loaded into the other slot), or x0 does not name it.
    pub const REFUSED: u64 = 2;
    /// Refused, the window untouched (Loading, `hv_abi` 0), because a real
    /// reading of CPUECTLR_EL1 has SMPEN clear: the core does not take the
    /// cluster's broadcast I-cache and TLB maintenance. The firmware sets
    /// SMPEN on every core and only a core reset clears it, so this means
    /// the radio core was reset; it stays unusable until the Pi restarts.
    /// (A register reading as zero, as QEMU's does, is no reading, and
    /// does not refuse: bcm2711's `cpuectlr`.)
    pub const NOT_COHERENT: u64 = 3;

    /// The code's name, for the kernel's message.
    pub const fn name(code: u64) -> &'static str {
        match code {
            PARKED => "parked",
            FAULTED => "faulted",
            REFUSED => "refused: not at its linked slot",
            NOT_COHERENT => "refused: the radio core is not coherent (reset?)",
            _ => "unknown exit code",
        }
    }
}

/// How long the kernel waits for the park's acknowledgement once the
/// window says Parked or Faulted. hv's work after writing either is a
/// set/way clean of its L1 and a dozen instructions: microseconds. A
/// thousand times that, and not so long that a Stop feels hung.
pub const ACK_TIMEOUT_MS: u32 = 100;

/// How long the kernel waits, after ringing the park for a START, for
/// hv's first sign of life: `hv_abi` written in the window, or the park's
/// acknowledgement (exits [`exit::REFUSED`] and [`exit::NOT_COHERENT`]
/// write nothing). Its entry takes well under a millisecond.
pub const ENTRY_TIMEOUT_MS: u32 = 1000;

/// The park's re-entry must be below this: the first gigabyte, where the
/// kernel's page allocator is, and below the ARM-local block's legacy
/// address. hv refuses to branch anywhere else (it waits for ever, and the
/// kernel's [`ENTRY_TIMEOUT_MS`] marks the slot Lost), because a bad x1
/// would send the core into memory nobody vouches for with its MMU off.
pub const PARK_LIMIT: u64 = 0x4000_0000;

/// The doorbells (notes/deskabi.md "Doorbells"): hv rings the kernel's
/// core 0 with this SGI, never by broadcast, when the events ring gains
/// records (at most once a millisecond) or it otherwise wants attention.
pub const SGI_TO_DESK: u32 = 8;
/// The kernel rings hv's radio core with this SGI, never by broadcast:
/// wakes a WFI so hv serves the rings at once rather than waiting for its
/// next housekeeping tick.
pub const SGI_TO_RADIO: u32 = 9;

/// How long `heartbeat` (the window header's housekeeping tick count) may
/// go without changing before the kernel calls the core "not responding"
/// (R3) rather than waiting longer: hv beats at every housekeeping tick
/// in every state it owns, so a real stall means the core is wedged.
pub const HEARTBEAT_TIMEOUT_MS: u32 = 1000;
