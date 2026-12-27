//! Instructions to text, in the syntax `assemble` reads - so assembling a
//! disassembly gives back an equivalent instruction.

use crate::enc::*;
use alloc::format;
use alloc::string::String;

fn field(w: u64, shift: u32, bits: u32) -> u8 {
    ((w >> shift) & ((1 << bits) - 1)) as u8
}

fn src_text(w: u64, mux: u8) -> String {
    let sig = field(w, SIG_SHIFT, 4);
    let ra = field(w, RADDR_A_SHIFT, 6);
    let rb = field(w, RADDR_B_SHIFT, 6);
    match mux {
        0..=5 => format!("r{mux}"),
        MUX_A if ra < 32 => format!("ra{ra}"),
        MUX_A => String::from(read_name(true, ra).unwrap_or("?")),
        _ if sig == SIG_SMALL_IMM => small_imm_text(rb),
        _ if rb < 32 => format!("rb{rb}"),
        _ => String::from(read_name(false, rb).unwrap_or("?")),
    }
}

fn dst_text(file_a: bool, addr: u8) -> String {
    match addr {
        0..=31 => format!("{}{addr}", if file_a { "ra" } else { "rb" }),
        32..=35 => format!("r{}", addr - 32),
        37 => String::from(if file_a { "r5quad" } else { "r5rep" }),
        _ => String::from(write_name(file_a, addr).unwrap_or("?")),
    }
}

fn mods(cond: u8, setf: bool) -> String {
    let mut m = String::new();
    if setf {
        m.push_str(".setf");
    }
    if cond != 1 {
        m.push('.');
        m.push_str(CONDS[cond as usize]);
    }
    m
}

pub fn disassemble(w: u64) -> String {
    let sig = field(w, SIG_SHIFT, 4);
    let ws = w & WS != 0;
    let sf = w & SF != 0;
    let waddr_add = field(w, WADDR_ADD_SHIFT, 6);
    let waddr_mul = field(w, WADDR_MUL_SHIFT, 6);
    // ws = 0: add writes file A, mul file B.
    let add_dst = dst_text(!ws, waddr_add);
    let mul_dst = dst_text(ws, waddr_mul);
    match sig {
        SIG_BRANCH => {
            let cond = field(w, BRANCH_COND_SHIFT, 4);
            let rel = w & BRANCH_REL != 0;
            let mut s = String::from(if rel { "brr" } else { "bra" });
            if cond != 15 {
                s.push('.');
                s.push_str(BRANCH_CONDS[cond as usize]);
            }
            let imm = w as u32;
            if waddr_add != WADDR_NOP {
                s.push_str(&format!(" {add_dst},"));
            }
            if rel {
                s.push_str(&format!(" {}", imm as i32));
            } else {
                s.push_str(&format!(" {imm:#x}"));
            }
            s
        }
        SIG_LOAD_IMM => {
            let mode = field(w, UNPACK_SHIFT, 3);
            if mode == 4 {
                let n = w & 0xF;
                return format!("{} {n}", if w & (1 << 4) != 0 { "sacq" } else { "srel" });
            }
            let cond = field(w, COND_ADD_SHIFT, 3);
            let mut s = format!("ldi{} {add_dst}", mods(cond, sf));
            if waddr_mul != WADDR_NOP {
                s.push_str(&format!(", {mul_dst}"));
            }
            s.push_str(&format!(", {:#x}", w as u32));
            s
        }
        _ => {
            let op_add = field(w, OP_ADD_SHIFT, 5);
            let op_mul = field(w, OP_MUL_SHIFT, 3);
            let add = if op_add == 0 {
                String::from("nop")
            } else {
                let cond = field(w, COND_ADD_SHIFT, 3);
                format!(
                    "{}{} {add_dst}, {}, {}",
                    ADD_OPS[op_add as usize],
                    mods(cond, sf),
                    src_text(w, field(w, ADD_A_SHIFT, 3)),
                    src_text(w, field(w, ADD_B_SHIFT, 3))
                )
            };
            let pack = if w & PM != 0 {
                match field(w, PACK_SHIFT, 4) {
                    3 => ".8888",
                    4 => ".8a",
                    5 => ".8b",
                    6 => ".8c",
                    7 => ".8d",
                    _ => "",
                }
            } else {
                ""
            };
            let mul = if op_mul == 0 {
                String::from("nop")
            } else {
                let cond = field(w, COND_MUL_SHIFT, 3);
                format!(
                    "{}{} {mul_dst}{pack}, {}, {}",
                    MUL_OPS[op_mul as usize],
                    mods(cond, sf && op_add == 0),
                    src_text(w, field(w, MUL_A_SHIFT, 3)),
                    src_text(w, field(w, MUL_B_SHIFT, 3))
                )
            };
            let signal = if sig == SIG_NONE || sig == SIG_SMALL_IMM { "" } else { SIGNALS[sig as usize] };
            match (op_add, op_mul, signal) {
                (0, 0, "") => String::from("nop"),
                (0, 0, s) => String::from(s),
                (_, _, "") => format!("{add} ; {mul}"),
                (_, _, s) => format!("{add} ; {mul} ; {s}"),
            }
        }
    }
}
