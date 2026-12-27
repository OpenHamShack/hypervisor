use crate::{Flow, Insn, Text};

#[derive(Clone, Copy)]
enum Offset {
    Imm(u32),
    Reg(u32, u32, u32),
}

fn offset(text: &mut Text, off: Offset, add: bool) {
    match off {
        Offset::Imm(value) => text.imm(value, !add),
        Offset::Reg(reg, kind, amount) => {
            if !add {
                text.push("-");
            }
            text.reg(reg);
            text.shift(kind, amount);
        }
    }
}

fn address(text: &mut Text, n: u32, off: Offset, p: bool, u: bool, w: bool) {
    text.push("[");
    text.reg(n);
    if p {
        if !matches!(off, Offset::Imm(0)) {
            text.sep();
            offset(text, off, u);
        }
        text.push("]");
        if w {
            text.push("!");
        }
    } else {
        text.push("], ");
        offset(text, off, u);
    }
}

fn literal(i: &mut Insn, addr: u32, offset: u32, add: bool) {
    let base = addr.wrapping_add(8) & !3;
    let target = if add {
        base.wrapping_add(offset)
    } else {
        base.wrapping_sub(offset)
    };
    i.target = Some(target);
    i.text.literal(target);
}

pub(super) fn single(w: u32, addr: u32) -> Option<Insn> {
    let p = w & (1 << 24) != 0;
    let u = w & (1 << 23) != 0;
    let b = w & (1 << 22) != 0;
    let wb = w & (1 << 21) != 0;
    let load = w & (1 << 20) != 0;
    let n = (w >> 16) & 15;
    let t = (w >> 12) & 15;
    let register = w & (1 << 25) != 0;
    let unpriv = !p && wb;
    let wback = !p || wb;
    if (wback && (n == 15 || n == t)) || ((b || unpriv) && t == 15) {
        return None;
    }
    if register && (w & 15 == 15 || w & 0x10 != 0) {
        return None;
    }
    let off = if register {
        Offset::Reg(w & 15, (w >> 5) & 3, (w >> 7) & 31)
    } else {
        Offset::Imm(w & 0xfff)
    };
    let mut i = Insn::valid(w);
    let stack = !b
        && !register
        && n == 13
        && w & 0xfff == 4
        && ((load && !p && u && !wb) || (!load && p && !u && wb));
    if stack {
        i.text
            .mnemonic(if load { "pop" } else { "push" }, false, i.cond);
        i.text.push(" ");
        i.text.list(1 << t);
    } else {
        let name = match (load, b, unpriv) {
            (false, false, false) => "str",
            (true, false, false) => "ldr",
            (false, true, false) => "strb",
            (true, true, false) => "ldrb",
            (false, false, true) => "strt",
            (true, false, true) => "ldrt",
            (false, true, true) => "strbt",
            (true, true, true) => "ldrbt",
        };
        i.text.mnemonic(name, false, i.cond);
        i.text.push(" ");
        i.text.reg(t);
        i.text.sep();
        address(&mut i.text, n, off, p, u, wb);
    }
    if load && t == 15 {
        i.flow = if stack { Flow::Return } else { Flow::Indirect };
    }
    if load && n == 15 && !register {
        literal(&mut i, addr, w & 0xfff, u);
    }
    Some(i)
}

pub(super) fn extra(w: u32, addr: u32) -> Option<Insn> {
    let p = w & (1 << 24) != 0;
    let u = w & (1 << 23) != 0;
    let immediate = w & (1 << 22) != 0;
    let wb = w & (1 << 21) != 0;
    let l = w & (1 << 20) != 0;
    let n = (w >> 16) & 15;
    let t = (w >> 12) & 15;
    let op = (w >> 5) & 3;
    let dual = op >= 2 && !l;
    let load = l || op == 2;
    let unpriv = !p && wb;
    let wback = !p || wb;
    let imm = ((w >> 4) & 0xf0) | (w & 15);
    let m = w & 15;
    if op == 0 || t == 15 || (wback && (n == 15 || n == t)) {
        return None;
    }
    if !immediate && (w & 0xf00 != 0 || m == 15) {
        return None;
    }
    if dual && (t & 1 != 0 || t >= 14 || unpriv || (wback && n == t + 1)) {
        return None;
    }
    if dual && load && !immediate && (m == t || m == t + 1) {
        return None;
    }
    let name = match (op, l, unpriv) {
        (1, false, false) => "strh",
        (1, true, false) => "ldrh",
        (1, false, true) => "strht",
        (1, true, true) => "ldrht",
        (2, false, false) => "ldrd",
        (3, false, false) => "strd",
        (2, true, false) => "ldrsb",
        (3, true, false) => "ldrsh",
        (2, true, true) => "ldrsbt",
        (3, true, true) => "ldrsht",
        _ => return None,
    };
    let mut i = Insn::valid(w);
    i.text.mnemonic(name, false, i.cond);
    i.text.push(" ");
    i.text.reg(t);
    i.text.sep();
    if dual {
        i.text.reg(t + 1);
        i.text.sep();
    }
    address(
        &mut i.text,
        n,
        if immediate {
            Offset::Imm(imm)
        } else {
            Offset::Reg(m, 0, 0)
        },
        p,
        u,
        wb,
    );
    if load && n == 15 && immediate {
        literal(&mut i, addr, imm, u);
    }
    Some(i)
}

pub(super) fn sync(w: u32) -> Option<Insn> {
    let n = (w >> 16) & 15;
    let d = (w >> 12) & 15;
    let m = w & 15;
    let mut i = Insn::valid(w);
    if w & 0x0fb0_0ff0 == 0x0100_0090 {
        if n == 15 || d == 15 || m == 15 || n == d || n == m {
            return None;
        }
        i.text.mnemonic(
            if w & (1 << 22) != 0 { "swpb" } else { "swp" },
            false,
            i.cond,
        );
        i.text.push(" ");
        i.text.reg(d);
        i.text.sep();
        i.text.reg(m);
        i.text.sep();
    } else {
        if w & 0x0f80_0ff0 != 0x0180_0f90 || n == 15 || d == 15 {
            return None;
        }
        let op = (w >> 20) & 7;
        let load = op & 1 != 0;
        let dual = op & 6 == 2;
        let t = if load { d } else { m };
        if t == 15 || (load && m != 15) {
            return None;
        }
        if dual && (t & 1 != 0 || t >= 14) {
            return None;
        }
        if !load && (d == n || d == t || (dual && d == t + 1)) {
            return None;
        }
        i.text.mnemonic(
            [
                "strex", "ldrex", "strexd", "ldrexd", "strexb", "ldrexb", "strexh", "ldrexh",
            ][op as usize],
            false,
            i.cond,
        );
        i.text.push(" ");
        if !load {
            i.text.reg(d);
            i.text.sep();
        }
        i.text.reg(t);
        i.text.sep();
        if dual {
            i.text.reg(t + 1);
            i.text.sep();
        }
    }
    i.text.push("[");
    i.text.reg(n);
    i.text.push("]");
    Some(i)
}

pub(super) fn multiple(w: u32) -> Option<Insn> {
    let p = w & (1 << 24) != 0;
    let u = w & (1 << 23) != 0;
    let user = w & (1 << 22) != 0;
    let wb = w & (1 << 21) != 0;
    let load = w & (1 << 20) != 0;
    let n = (w >> 16) & 15;
    let mask = w & 0xffff;
    let pc = mask & 0x8000 != 0;
    if n == 15 || mask == 0 {
        return None;
    }
    if load && wb && mask & (1 << n) != 0 {
        return None;
    }
    // In a user-register transfer writeback is forbidden. Exception-return
    // LDM (S=1 with PC) is a distinct form which does allow writeback.
    if user && wb && (!load || !pc) {
        return None;
    }
    let mut i = Insn::valid(w);
    let stack = !user && wb && n == 13 && ((load && !p && u) || (!load && p && !u));
    if stack {
        i.text
            .mnemonic(if load { "pop" } else { "push" }, false, i.cond);
    } else {
        i.text.push(if load { "ldm" } else { "stm" });
        i.text.push(match (p, u) {
            (false, true) => "ia",
            (true, true) => "ib",
            (false, false) => "da",
            (true, false) => "db",
        });
        i.text.mnemonic("", false, i.cond);
    }
    i.text.push(" ");
    if !stack {
        i.text.reg(n);
        if wb {
            i.text.push("!");
        }
        i.text.sep();
    }
    i.text.list(mask);
    if user {
        i.text.push("^");
    }
    if load && pc {
        i.flow = if user {
            Flow::Exception
        } else if wb && n == 13 {
            Flow::Return
        } else {
            Flow::Indirect
        };
    }
    Some(i)
}
