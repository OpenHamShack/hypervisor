//! Functional execution support. Unsupported instructions/modes stop explicitly.
//! See notes/c55x-exec.md for the supported subset and timing limitations.
mod boot;
mod cpu;
mod memory;
mod registers;
mod trace;

pub use boot::{BootError, BootTable};
pub use cpu::{Cpu, Fault, FaultKind, StackMode, Step};
pub use memory::{Bus, BusError, Memory, Ram};
pub use registers::{Reg, Registers};
pub use trace::{Event, Trace};

/// Licensed IC-9700 payloads: execution is permitted; observation is suppressed.
pub const fn opaque(pc: u32) -> bool {
    (pc >= 0x30000 && pc < 0x3b636) || (pc >= 0x3fbf0 && pc < 0x4b226)
}
