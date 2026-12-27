//! The VideoCore IV QPU instruction set: assembler and disassembler.
//!
//! Copied unchanged from the sibling kernel (at bf589f39e), where
//! it assembles every shader that has drawn on the board. Fixes belong
//! there first; this copy follows.
//!
//! Instructions are 64 bits. Field layout from Broadcom's "VideoCore IV 3D
//! Architecture Reference Guide" (2014), cross-checked against Mesa's
//! vc4_qpu_defines.h and, in the tests, against an independent assembler
//! (py-videocore).
//!
//! An ALU instruction issues one add-pipe and one mul-pipe operation. Each
//! reads two of: accumulators r0-r5, one register-file A location, one
//! register-file B location (or a small immediate in B's place). Each writes
//! to an accumulator or to a register file; the WS bit swaps which pipe
//! writes which file. That allocation - who reads what through which mux,
//! who writes which file - is the assembler's real work.
//!
//! Syntax (one instruction per line, `#` comments, `name:` labels):
//!
//!   fadd r0, r1, ra2 ; fmul rb3, r0, r1     both pipes
//!   add.setf.ifz ra1, r0, 4                 flags, condition, small imm
//!   mov r0, unif ; nop ; ldtmu0             a signal after the ops
//!   ldi rb5, 0x3f800000
//!   brr.anyz loop                           relative branch to a label
//!   thrend                                  signal alone (nop ; nop)
//!   sacq 3  /  srel 3                       semaphores
#![no_std]

extern crate alloc;

mod asm;
mod disasm;
pub mod enc;

pub use asm::{AsmError, assemble};
pub use disasm::disassemble;
