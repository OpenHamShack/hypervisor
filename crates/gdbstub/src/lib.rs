//! A GDB Remote Serial Protocol stub for an AArch32 guest, independent of
//! the hypervisor that runs it.
//!
//! - `packet`: framing (`$data#cs`, acks, escapes, the interrupt byte),
//!   both ways, streaming: a reply is checksummed as it is written, so no
//!   reply needs a buffer of its own.
//! - `regs`: the register file GDB sees (r0-r15, cpsr, d0-d31, fpscr) and
//!   the target description that names it.
//! - `walk`: guest virtual to guest physical through the guest's own
//!   short-descriptor tables, as a debugger needs it: reading the tables,
//!   ignoring permissions (a debugger may write a read-only code page).
//! - `stub`: the commands, against a `Target` the hypervisor implements.
//!
//! Written from GDB's documented protocol (the GDB manual, appendix E,
//! "GDB Remote Serial Protocol", and "Target Descriptions"); nothing is
//! taken from gdbserver or QEMU's gdbstub.
#![cfg_attr(not(test), no_std)]

pub mod hex;
pub mod packet;
pub mod regs;
pub mod stub;
pub mod walk;
