//! Field layout and the instruction model.

use alloc::string::String;

pub const SIG_SHIFT: u32 = 60;
pub const UNPACK_SHIFT: u32 = 57;
pub const PM: u64 = 1 << 56;
pub const PACK_SHIFT: u32 = 52;
pub const COND_ADD_SHIFT: u32 = 49;
pub const COND_MUL_SHIFT: u32 = 46;
pub const SF: u64 = 1 << 45;
pub const WS: u64 = 1 << 44;
pub const WADDR_ADD_SHIFT: u32 = 38;
pub const WADDR_MUL_SHIFT: u32 = 32;
pub const OP_MUL_SHIFT: u32 = 29;
pub const OP_ADD_SHIFT: u32 = 24;
pub const RADDR_A_SHIFT: u32 = 18;
pub const RADDR_B_SHIFT: u32 = 12;
pub const ADD_A_SHIFT: u32 = 9;
pub const ADD_B_SHIFT: u32 = 6;
pub const MUL_A_SHIFT: u32 = 3;
pub const MUL_B_SHIFT: u32 = 0;
pub const BRANCH_COND_SHIFT: u32 = 52;
pub const BRANCH_REL: u64 = 1 << 51;
pub const BRANCH_REG: u64 = 1 << 50;
pub const BRANCH_RADDR_A_SHIFT: u32 = 45;

pub const SIG_SMALL_IMM: u8 = 13;
pub const SIG_LOAD_IMM: u8 = 14;
pub const SIG_BRANCH: u8 = 15;
pub const SIG_NONE: u8 = 1;

pub const SIGNALS: [&str; 13] = [
    "bkpt", "", "thrsw", "thrend", "sbwait", "sbdone", "lthrsw", "loadcv", "loadc", "ldcend", "ldtmu0", "ldtmu1", "loadam",
];

pub const ADD_OPS: [&str; 32] = [
    "nop", "fadd", "fsub", "fmin", "fmax", "fminabs", "fmaxabs", "ftoi", "itof", "", "", "", "add", "sub", "shr", "asr",
    "ror", "shl", "min", "max", "and", "or", "xor", "not", "clz", "", "", "", "", "", "v8adds", "v8subs",
];

pub const MUL_OPS: [&str; 8] = ["nop", "fmul", "mul24", "v8muld", "v8min", "v8max", "v8adds", "v8subs"];

/// Condition suffixes, by code: never, always, zs, zc, ns, nc, cs, cc.
pub const CONDS: [&str; 8] = ["never", "", "ifz", "ifnz", "ifn", "ifnn", "ifc", "ifnc"];

pub const BRANCH_CONDS: [&str; 16] = [
    "allz", "allnz", "anyz", "anynz", "alln", "allnn", "anyn", "anynn", "allc", "allnc", "anyc", "anync", "", "", "", "",
];

pub const MUX_R0: u8 = 0;
pub const MUX_R5: u8 = 5;
pub const MUX_A: u8 = 6;
pub const MUX_B: u8 = 7;

pub const RADDR_NOP: u8 = 39;
pub const WADDR_NOP: u8 = 39;

/// A source operand as written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Src {
    Acc(u8),
    /// A register-file A read address (0-31 = ra0-31, or a special).
    A(u8),
    B(u8),
    /// A special readable from either file (unif, vary, nop, vpm...): the
    /// assembler picks whichever is free.
    Either(u8),
    SmallImm(u8),
}

/// A destination as written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dst {
    /// r0-r3 and r5 live at write addresses 32-35 and 37 in both files.
    Acc(u8),
    A(u8),
    B(u8),
    /// A peripheral address present in both files (tmu0_s, sfu_recip...).
    Either(u8),
}

/// Names of read addresses 32-63: (A-file name, B-file name).
pub fn read_name(file_a: bool, addr: u8) -> Option<&'static str> {
    Some(match (addr, file_a) {
        (32, _) => "unif",
        (35, _) => "vary",
        (38, true) => "elem_num",
        (38, false) => "qpu_num",
        (39, _) => "nop",
        (41, true) => "x_coord",
        (41, false) => "y_coord",
        (42, true) => "ms_flags",
        (42, false) => "rev_flag",
        (48, _) => "vpm",
        (49, true) => "vpm_ld_busy",
        (49, false) => "vpm_st_busy",
        (50, true) => "vpm_ld_wait",
        (50, false) => "vpm_st_wait",
        (51, _) => "mutex",
        _ => return None,
    })
}

/// Names of write addresses 36-63 (32-35 and 37 are accumulators).
pub fn write_name(file_a: bool, addr: u8) -> Option<&'static str> {
    Some(match (addr, file_a) {
        (36, _) => "tmu_noswap",
        (38, _) => "host_int",
        (39, _) => "nop",
        (40, _) => "unif_addr",
        (41, true) => "quad_x",
        (41, false) => "quad_y",
        (42, true) => "ms_flags",
        (42, false) => "rev_flag",
        (43, _) => "tlb_stencil",
        (44, _) => "tlb_z",
        (45, _) => "tlb_colour_ms",
        (46, _) => "tlb_colour_all",
        (47, _) => "tlb_alpha_mask",
        (48, _) => "vpm",
        (49, true) => "vr_setup",
        (49, false) => "vw_setup",
        (50, true) => "vr_addr",
        (50, false) => "vw_addr",
        (51, _) => "mutex_release",
        (52, _) => "sfu_recip",
        (53, _) => "sfu_recipsqrt",
        (54, _) => "sfu_exp",
        (55, _) => "sfu_log",
        (56, _) => "tmu0_s",
        (57, _) => "tmu0_t",
        (58, _) => "tmu0_r",
        (59, _) => "tmu0_b",
        (60, _) => "tmu1_s",
        (61, _) => "tmu1_t",
        (62, _) => "tmu1_r",
        (63, _) => "tmu1_b",
        _ => return None,
    })
}

/// The value of small immediate code `c`, as text.
pub fn small_imm_text(c: u8) -> String {
    match c {
        0..=15 => alloc::format!("{c}"),
        16..=31 => alloc::format!("{}", c as i32 - 32),
        32..=39 => alloc::format!("{:.1}", (1u32 << (c - 32)) as f32),
        40..=47 => alloc::format!("1/{}", 1u32 << (48 - c)),
        48 => String::from("<<r5"),
        _ => alloc::format!("<<{}", c - 48),
    }
}

/// The small immediate code for an integer, if it has one.
pub fn small_imm_int(v: i64) -> Option<u8> {
    match v {
        0..=15 => Some(v as u8),
        -16..=-1 => Some((v + 32) as u8),
        _ => None,
    }
}

/// The small immediate code for a float, if it has one (powers of two
/// from 1/256 to 128).
pub fn small_imm_float(v: f64) -> Option<u8> {
    (0..8).find(|&k| v == (1u32 << k) as f64).map(|k| 32 + k as u8).or_else(|| {
        (1..=8).find(|&k| v == 1.0 / (1u32 << k) as f64).map(|k| 48 - k as u8)
    })
}
