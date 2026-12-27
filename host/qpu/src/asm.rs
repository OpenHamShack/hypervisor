//! Text to instructions.

use crate::enc::*;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AsmError {
    pub line: usize,
    pub message: String,
}

type R<T> = Result<T, String>;

#[derive(Default, Clone, Copy)]
struct Mods {
    cond: Option<u8>,
    setf: bool,
}

fn split_mods(word: &str) -> R<(&str, Mods, Option<u8>)> {
    let mut parts = word.split('.');
    let name = parts.next().unwrap_or("");
    let mut m = Mods::default();
    let mut bcond = None;
    for p in parts {
        if p == "setf" {
            m.setf = true;
        } else if let Some(c) = CONDS.iter().position(|c| !c.is_empty() && *c == p) {
            m.cond = Some(c as u8);
        } else if let Some(c) = BRANCH_CONDS.iter().position(|c| !c.is_empty() && *c == p) {
            bcond = Some(c as u8);
        } else {
            return Err(format!("unknown modifier .{p}"));
        }
    }
    Ok((name, m, bcond))
}

fn parse_src(t: &str) -> R<Src> {
    let t = t.trim();
    if let Some(n) = t.strip_prefix('r').and_then(|n| n.parse::<u8>().ok())
        && n <= 5
    {
        return Ok(Src::Acc(n));
    }
    if let Some(n) = t.strip_prefix("ra").and_then(|n| n.parse::<u8>().ok())
        && n < 32
    {
        return Ok(Src::A(n));
    }
    if let Some(n) = t.strip_prefix("rb").and_then(|n| n.parse::<u8>().ok())
        && n < 32
    {
        return Ok(Src::B(n));
    }
    let special = match t {
        "unif" => Some(Src::Either(32)),
        "vary" => Some(Src::Either(35)),
        "elem_num" => Some(Src::A(38)),
        "qpu_num" => Some(Src::B(38)),
        "nop" => Some(Src::Either(39)),
        "x_coord" => Some(Src::A(41)),
        "y_coord" => Some(Src::B(41)),
        "ms_flags" => Some(Src::A(42)),
        "rev_flag" => Some(Src::B(42)),
        "vpm" => Some(Src::Either(48)),
        "vpm_ld_busy" => Some(Src::A(49)),
        "vpm_st_busy" => Some(Src::B(49)),
        "vpm_ld_wait" => Some(Src::A(50)),
        "vpm_st_wait" => Some(Src::B(50)),
        "mutex" => Some(Src::Either(51)),
        _ => None,
    };
    if let Some(s) = special {
        return Ok(s);
    }
    if let Some(den) = t.strip_prefix("1/") {
        let d: f64 = den.parse().map_err(|_| format!("bad operand {t}"))?;
        return small_imm_float(1.0 / d).map(Src::SmallImm).ok_or_else(|| format!("{t} is not a small immediate"));
    }
    if t.contains('.') {
        let v: f64 = t.parse().map_err(|_| format!("bad operand {t}"))?;
        return small_imm_float(v).map(Src::SmallImm).ok_or_else(|| format!("{t} is not a small immediate"));
    }
    let v = parse_int(t)?;
    small_imm_int(v).map(Src::SmallImm).ok_or_else(|| format!("{t} is not a small immediate (-16..15); use ldi"))
}

fn parse_int(t: &str) -> R<i64> {
    let (neg, body) = match t.strip_prefix('-') {
        Some(b) => (true, b),
        None => (false, t),
    };
    let v = if let Some(h) = body.strip_prefix("0x") {
        i64::from_str_radix(h, 16)
    } else {
        body.parse::<i64>()
    }
    .map_err(|_| format!("bad number {t}"))?;
    Ok(if neg { -v } else { v })
}

fn parse_dst(t: &str) -> R<Dst> {
    let t = t.trim();
    if let Some(n) = t.strip_prefix('r').and_then(|n| n.parse::<u8>().ok())
        && n <= 3
    {
        return Ok(Dst::Acc(n));
    }
    if let Some(n) = t.strip_prefix("ra").and_then(|n| n.parse::<u8>().ok())
        && n < 32
    {
        return Ok(Dst::A(n));
    }
    if let Some(n) = t.strip_prefix("rb").and_then(|n| n.parse::<u8>().ok())
        && n < 32
    {
        return Ok(Dst::B(n));
    }
    Ok(match t {
        "r5quad" => Dst::A(37),
        "r5rep" | "r5" => Dst::B(37),
        "quad_x" => Dst::A(41),
        "quad_y" => Dst::B(41),
        "ms_flags" => Dst::A(42),
        "rev_flag" => Dst::B(42),
        "vr_setup" => Dst::A(49),
        "vw_setup" => Dst::B(49),
        "vr_addr" => Dst::A(50),
        "vw_addr" => Dst::B(50),
        _ => {
            let addr = (36..64u8).find(|&a| write_name(true, a) == Some(t)).ok_or_else(|| format!("unknown destination {t}"))?;
            Dst::Either(addr)
        }
    })
}

/// One pipe's operation, parsed.
struct Op {
    code: u8,
    dst: Dst,
    a: Src,
    b: Src,
    mods: Mods,
    pack: u8,
}

fn parse_op(text: &str, add: bool) -> R<Op> {
    let text = text.trim();
    let (word, rest) = text.split_once(char::is_whitespace).unwrap_or((text, ""));
    let (name, mods, _) = split_mods(word)?;
    let args: Vec<&str> = if rest.trim().is_empty() { Vec::new() } else { rest.split(',').collect() };
    if name == "nop" {
        return Ok(Op { code: 0, dst: Dst::Either(WADDR_NOP), a: Src::Acc(0), b: Src::Acc(0), mods, pack: 0 });
    }
    // Aliases: mov is OR (add pipe) or V8MIN (mul pipe) of a value with
    // itself, as Broadcom's documentation suggests.
    let (name, args) = match (name, args.len()) {
        ("mov", 2) => (if add { "or" } else { "v8min" }, alloc::vec![args[0], args[1], args[1]]),
        ("not" | "clz" | "ftoi" | "itof", 2) => (name, alloc::vec![args[0], args[1], args[1]]),
        _ => (name, args),
    };
    if args.len() != 3 {
        return Err(format!("{name} takes a destination and two sources"));
    }
    let code = if add { ADD_OPS.iter().position(|o| !o.is_empty() && *o == name) } else { MUL_OPS.iter().position(|o| *o == name) }
        .ok_or_else(|| format!("{name} is not a {} operation", if add { "add-pipe" } else { "mul-pipe" }))?;
    let (dst_text, pack) = split_pack(args[0].trim())?;
    if pack != 0 && add {
        return Err(String::from("colour packing is a mul-pipe feature (dst.8a etc. on the second operation)"));
    }
    Ok(Op { code: code as u8, dst: parse_dst(dst_text)?, a: parse_src(args[1])?, b: parse_src(args[2])?, mods, pack })
}

/// `r3.8a` -> ("r3", 4): the mul pipe's float-to-colour packs (with PM set):
/// .8888 replicates to every byte, .8a-.8d write one byte.
fn split_pack(t: &str) -> R<(&str, u8)> {
    match t.split_once('.') {
        None => Ok((t, 0)),
        Some((d, p)) => {
            let code = match p {
                "8888" => 3,
                "8a" => 4,
                "8b" => 5,
                "8c" => 6,
                "8d" => 7,
                _ => return Err(format!("unknown pack .{p}")),
            };
            Ok((d, code))
        }
    }
}

/// Read ports of one instruction, filled in as operands are placed.
#[derive(Default)]
struct Ports {
    raddr_a: Option<u8>,
    raddr_b: Option<u8>,
    small_imm: Option<u8>,
}

impl Ports {
    fn fixed(&mut self, s: Src) -> R<Option<u8>> {
        Ok(Some(match s {
            Src::Acc(n) => n,
            Src::A(x) => {
                match self.raddr_a {
                    Some(y) if y != x => return Err(String::from("two different register-file A reads")),
                    _ => self.raddr_a = Some(x),
                }
                MUX_A
            }
            Src::B(x) => {
                if self.small_imm.is_some() || self.raddr_b.is_some_and(|y| y != x) {
                    return Err(String::from("two different register-file B reads (or a B read and an immediate)"));
                }
                self.raddr_b = Some(x);
                MUX_B
            }
            Src::SmallImm(c) => {
                if self.raddr_b.is_some() || self.small_imm.is_some_and(|d| d != c) {
                    return Err(String::from("an immediate needs register-file B's read port, which is taken"));
                }
                self.small_imm = Some(c);
                MUX_B
            }
            Src::Either(_) => return Ok(None),
        }))
    }

    fn either(&mut self, x: u8) -> R<u8> {
        if self.raddr_a.is_none_or(|y| y == x) {
            self.raddr_a = Some(x);
            Ok(MUX_A)
        } else if self.small_imm.is_none() && self.raddr_b.is_none_or(|y| y == x) {
            self.raddr_b = Some(x);
            Ok(MUX_B)
        } else {
            Err(String::from("no read port left"))
        }
    }
}

/// Which file each pipe writes: (ws bit, add waddr, mul waddr).
fn place_writes(add: Dst, mul: Dst) -> R<(bool, u8, u8)> {
    // What each destination demands of WS: Some(false) = "add writes A".
    let want = |d: Dst, is_add: bool| -> Option<bool> {
        match d {
            Dst::A(_) => Some(!is_add),
            Dst::B(_) => Some(is_add),
            _ => None,
        }
    };
    let ws = match (want(add, true), want(mul, false)) {
        (Some(x), Some(y)) if x != y => return Err(String::from("both pipes need the same register file")),
        (Some(x), _) | (_, Some(x)) => x,
        _ => false,
    };
    let addr = |d: Dst| match d {
        Dst::Acc(n) => 32 + n,
        Dst::A(x) | Dst::B(x) | Dst::Either(x) => x,
    };
    Ok((ws, addr(add), addr(mul)))
}

fn signal(name: &str) -> Option<u8> {
    SIGNALS.iter().position(|s| !s.is_empty() && *s == name).map(|i| i as u8)
}

fn encode_alu(parts: &[&str]) -> R<u64> {
    let mut sig = SIG_NONE;
    let mut ops: Vec<&str> = parts.to_vec();
    if let Some(last) = ops.last()
        && let Some(s) = signal(last.trim())
    {
        sig = s;
        ops.pop();
    }
    let add = parse_op(ops.first().copied().unwrap_or("nop"), true)?;
    let mul = parse_op(ops.get(1).copied().unwrap_or("nop"), false)?;
    if ops.len() > 2 {
        return Err(String::from("too many parts"));
    }
    let mut ports = Ports::default();
    let srcs = [add.a, add.b, mul.a, mul.b];
    let active = [add.code != 0, add.code != 0, mul.code != 0, mul.code != 0];
    let mut mux = [0u8; 4];
    for i in 0..4 {
        if active[i]
            && let Some(m) = ports.fixed(srcs[i])?
        {
            mux[i] = m;
        }
    }
    for i in 0..4 {
        if let (true, Src::Either(x)) = (active[i], srcs[i]) {
            mux[i] = ports.either(x)?;
        }
    }
    let (ws, waddr_add, waddr_mul) =
        place_writes(if add.code != 0 { add.dst } else { Dst::Either(WADDR_NOP) }, if mul.code != 0 { mul.dst } else { Dst::Either(WADDR_NOP) })?;
    if ports.small_imm.is_some() {
        if sig != SIG_NONE {
            return Err(String::from("a small immediate cannot share an instruction with a signal"));
        }
        sig = SIG_SMALL_IMM;
    }
    let cond = |op: &Op| if op.code == 0 { 0 } else { op.mods.cond.unwrap_or(1) } as u64;
    let sf = if add.code != 0 { add.mods.setf } else { mul.mods.setf };
    let raddr_b = ports.small_imm.or(ports.raddr_b).unwrap_or(RADDR_NOP);
    let pack = if mul.code != 0 && mul.pack != 0 { PM | (mul.pack as u64) << PACK_SHIFT } else { 0 };
    Ok((sig as u64) << SIG_SHIFT
        | pack
        | cond(&add) << COND_ADD_SHIFT
        | cond(&mul) << COND_MUL_SHIFT
        | (if sf { SF } else { 0 })
        | (if ws { WS } else { 0 })
        | (waddr_add as u64) << WADDR_ADD_SHIFT
        | (waddr_mul as u64) << WADDR_MUL_SHIFT
        | (mul.code as u64) << OP_MUL_SHIFT
        | (add.code as u64) << OP_ADD_SHIFT
        | (ports.raddr_a.unwrap_or(RADDR_NOP) as u64) << RADDR_A_SHIFT
        | (raddr_b as u64) << RADDR_B_SHIFT
        | (mux[0] as u64) << ADD_A_SHIFT
        | (mux[1] as u64) << ADD_B_SHIFT
        | (mux[2] as u64) << MUL_A_SHIFT
        | (mux[3] as u64) << MUL_B_SHIFT)
}

/// Assemble a program; returns the instruction words.
pub fn assemble(source: &str) -> Result<Vec<u64>, AsmError> {
    // First pass: labels.
    let mut labels = BTreeMap::new();
    let mut count = 0usize;
    for line in source.lines() {
        let code = line.split('#').next().unwrap_or("").trim();
        let code = match code.split_once(':') {
            Some((l, rest)) if !l.contains(char::is_whitespace) && !l.contains(',') => {
                labels.insert(String::from(l.trim()), count);
                rest.trim()
            }
            _ => code,
        };
        if !code.is_empty() {
            count += 1;
        }
    }
    let mut out = Vec::with_capacity(count);
    for (n, line) in source.lines().enumerate() {
        let code = line.split('#').next().unwrap_or("").trim();
        let code = match code.split_once(':') {
            Some((l, rest)) if !l.contains(char::is_whitespace) && !l.contains(',') => rest.trim(),
            _ => code,
        };
        if code.is_empty() {
            continue;
        }
        let word = encode_line(code, out.len(), &labels).map_err(|message| AsmError { line: n + 1, message })?;
        out.push(word);
    }
    Ok(out)
}

fn encode_line(code: &str, pc: usize, labels: &BTreeMap<String, usize>) -> R<u64> {
    let first = code.split(|c: char| c.is_whitespace() || c == ';').next().unwrap_or("");
    let (name, mods, bcond) = split_mods(first)?;
    let rest = code[first.len()..].trim();
    match name {
        "ldi" => {
            let args: Vec<&str> = rest.split(',').map(str::trim).collect();
            let (dsts, imm) = args.split_at(args.len() - 1);
            let imm = imm[0];
            let value = if imm.contains('.') && !imm.starts_with("0x") {
                imm.parse::<f32>().map_err(|_| format!("bad float {imm}"))?.to_bits()
            } else {
                parse_int(imm)? as u32
            };
            let add_dst = dsts.first().map(|d| parse_dst(d)).transpose()?.unwrap_or(Dst::Either(WADDR_NOP));
            let mul_dst = dsts.get(1).map(|d| parse_dst(d)).transpose()?.unwrap_or(Dst::Either(WADDR_NOP));
            let (ws, wa, wm) = place_writes(add_dst, mul_dst)?;
            let cond = mods.cond.unwrap_or(1) as u64;
            Ok((SIG_LOAD_IMM as u64) << SIG_SHIFT
                | cond << COND_ADD_SHIFT
                | (if dsts.len() > 1 { cond } else { 0 }) << COND_MUL_SHIFT
                | (if mods.setf { SF } else { 0 })
                | (if ws { WS } else { 0 })
                | (wa as u64) << WADDR_ADD_SHIFT
                | (wm as u64) << WADDR_MUL_SHIFT
                | value as u64)
        }
        "sacq" | "srel" => {
            let n = parse_int(rest)?;
            if !(0..16).contains(&n) {
                return Err(String::from("semaphores are 0-15"));
            }
            Ok((SIG_LOAD_IMM as u64) << SIG_SHIFT
                | 4 << UNPACK_SHIFT
                | (WADDR_NOP as u64) << WADDR_ADD_SHIFT
                | (WADDR_NOP as u64) << WADDR_MUL_SHIFT
                | (if name == "sacq" { 1 << 4 } else { 0 })
                | n as u64)
        }
        "bra" | "brr" => {
            let args: Vec<&str> = rest.split(',').map(str::trim).filter(|s| !s.is_empty()).collect();
            let (link, target) = match args.len() {
                1 => (None, args[0]),
                2 => (Some(parse_dst(args[0])?), args[1]),
                _ => return Err(String::from("branch: [link,] target")),
            };
            let rel = name == "brr";
            let imm: u32 = match labels.get(target) {
                // Relative branches count from four instructions on (the
                // branch and its three delay slots), in bytes.
                Some(&t) if rel => ((t as i64 - (pc as i64 + 4)) * 8) as u32,
                Some(&t) => (t * 8) as u32,
                None => parse_int(target)? as u32,
            };
            let (ws, wa, _) = place_writes(link.unwrap_or(Dst::Either(WADDR_NOP)), Dst::Either(WADDR_NOP))?;
            Ok((SIG_BRANCH as u64) << SIG_SHIFT
                | (bcond.unwrap_or(15) as u64) << BRANCH_COND_SHIFT
                | (if rel { BRANCH_REL } else { 0 })
                | (if ws { WS } else { 0 })
                | (wa as u64) << WADDR_ADD_SHIFT
                | (WADDR_NOP as u64) << WADDR_MUL_SHIFT
                | imm as u64)
        }
        _ => {
            let parts: Vec<&str> = code.split(';').collect();
            // A lone signal means "nop ; nop ; signal".
            if parts.len() == 1
                && let Some(_) = signal(parts[0].trim())
            {
                return encode_alu(&["nop", "nop", parts[0]]);
            }
            encode_alu(&parts)
        }
    }
}
