//! Image-specific dialog breakpoints. Addresses are private runtime data.
pub const MAX: usize = 64;
pub const ACTIVE: usize = 4;
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Entry {
    pub guest: u8,
    pub hash: [u8; 32],
    /// Bit zero selects Thumb, as in a function pointer.
    pub pc: u32,
    pub variable: u32,
    /// Zero means no known deciding variable; otherwise 1, 2 or 4 bytes.
    pub width: u8,
}
#[derive(Clone, Copy)]
pub struct Table {
    pub entries: [Entry; MAX],
    pub len: usize,
}
impl Table {
    pub const fn new() -> Self {
        Self {
            entries: [Entry {
                guest: 0,
                hash: [0; 32],
                pc: 0,
                variable: 0,
                width: 0,
            }; MAX],
            len: 0,
        }
    }
    /// `dialog G SHA256 FUNCTION VARIABLE WIDTH`, comments and blank lines.
    pub fn parse(bytes: &[u8]) -> Result<Self, &'static str> {
        if bytes.len() > 16384 {
            return Err("dialog configuration too large");
        }
        let text = core::str::from_utf8(bytes).map_err(|_| "dialog configuration UTF-8")?;
        let mut table = Self::new();
        fn number(s: &str) -> Result<u32, &'static str> {
            if let Some(s) = s.strip_prefix("0x") {
                u32::from_str_radix(s, 16)
            } else {
                s.parse()
            }
            .map_err(|_| "dialog number")
        }
        for line in text.lines() {
            let line = line.split('#').next().unwrap().trim();
            if line.is_empty() {
                continue;
            }
            let mut w = line.split_ascii_whitespace();
            if w.next() != Some("dialog") {
                return Err("expected dialog");
            }
            let g = number(w.next().ok_or("dialog guest")?)?;
            if g > 1 {
                return Err("dialog guest");
            }
            let hex = w.next().ok_or("dialog hash")?;
            if hex.len() != 64 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err("dialog SHA256");
            }
            let mut hash = [0; 32];
            for (i, out) in hash.iter_mut().enumerate() {
                *out =
                    u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).map_err(|_| "dialog SHA256")?;
            }
            let pc = number(w.next().ok_or("dialog PC")?)?;
            let variable = number(w.next().ok_or("dialog variable")?)?;
            let width = number(w.next().ok_or("dialog width")?)?;
            if w.next().is_some()
                || pc & !1 == 0
                || (pc & 1 == 0 && pc & 3 != 0)
                || !matches!(width, 0 | 1 | 2 | 4)
                || (width == 0 && variable != 0)
                || (width != 0
                    && (variable == 0
                        || variable % width != 0
                        || variable.checked_add(width - 1).is_none()))
            {
                return Err("dialog address/width");
            }
            if table.len == MAX {
                return Err("too many dialog entries");
            }
            let same = table.entries[..table.len]
                .iter()
                .filter(|e| e.guest == g as u8 && e.hash == hash);
            if same.clone().any(|e| e.pc == pc) {
                return Err("duplicate dialog PC");
            }
            if same.count() == ACTIVE {
                return Err("too many dialog breakpoints for image");
            }
            table.entries[table.len] = Entry {
                guest: g as u8,
                hash,
                pc,
                variable,
                width: width as u8,
            };
            table.len += 1;
        }
        Ok(table)
    }
    pub fn select(&self, guest: u8, hash: [u8; 32]) -> ([Entry; ACTIVE], usize) {
        let mut out = [Entry::default(); ACTIVE];
        let mut n = 0;
        for e in &self.entries[..self.len] {
            if e.guest == guest && e.hash == hash {
                out[n] = *e;
                n += 1;
            }
        }
        (out, n)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn config_select_and_reject() {
        let h = "ab".repeat(32);
        let line = std::format!("dialog 1 {h} 0x1001 0x2000 2\n");
        let t = Table::parse(line.as_bytes()).unwrap();
        assert_eq!(t.select(1, [0xab; 32]).1, 1);
        assert_eq!(t.select(0, [0xab; 32]).1, 0);
        assert_eq!(t.select(1, [0; 32]).1, 0);
        assert!(Table::parse(line.repeat(2).as_bytes()).is_err());
        for bad in [
            line.replace("1001", "1002"),
            line.replace("2000 2", "2001 2"),
            line.replace(&h, "00"),
            line.replace(" 1 ", " 2 "),
            line.replace(" 2\n", " 3\n"),
        ] {
            assert!(Table::parse(bad.as_bytes()).is_err());
        }
        let many = (0..5)
            .map(|i| std::format!("dialog 0 {h} {} 0 0\n", 4096 + i * 4))
            .collect::<std::string::String>();
        assert!(Table::parse(many.as_bytes()).is_err());
    }
}

/// Recover A32 frames which use an unconditional PUSH containing LR, followed
/// by fixed SUB sp allocations before the first branch. Reject other SP writes,
/// epilogues, Thumb and unreadable code rather than guessing stack addresses.
/// The first LR is exact; later returns must be ARM BL/BLX return sites.
pub fn callers_arm(
    lr: u32,
    mut sp: u32,
    mut read: impl FnMut(u32) -> Option<u32>,
) -> ([u32; 12], usize) {
    fn callsite(ret: u32, read: &mut impl FnMut(u32) -> Option<u32>) -> Option<u32> {
        if ret & 3 != 0 {
            return None;
        }
        let pc = ret.checked_sub(4)?;
        let w = read(pc)?;
        if w & 0x0f000000 == 0x0b000000 || w & 0x0ffffff0 == 0x012fff30 {
            Some(pc)
        } else {
            None
        }
    }
    fn frame(pc: u32, read: &mut impl FnMut(u32) -> Option<u32>) -> Option<u32> {
        let mut start = pc;
        // A function can be large. Keep capture bounded even on corrupt LR.
        let mut found = false;
        for _ in 0..1024 {
            let w = read(start)?;
            if w & 0xffffc000 == 0xe92d4000 {
                found = true;
                break;
            }
            // Do not cross a preceding function's ordinary return while
            // looking for a prologue in a frameless/corrupt caller.
            if w & 0xffff8000 == 0xe8bd8000 || w == 0xe12fff1e {
                return None;
            }
            start = start.checked_sub(4)?;
        }
        if !found {
            return None;
        }
        let push = read(start)?;
        let mut depth = (push & 0xffff).count_ones() * 4;
        let mut branched = false;
        for a in (start.checked_add(4)?..=pc).step_by(4) {
            let w = read(a)?;
            // SUB sp,sp,#imm with ARM's rotated immediate.
            if w & 0xfffff000 == 0xe24dd000 {
                if branched {
                    return None;
                }
                let imm = (w & 255).rotate_right(((w >> 8) & 15) * 2);
                depth = depth.checked_add(imm)?;
            } else {
                // Any block transfer involving sp, or any data-processing /
                // load destination sp, makes this simple frame unprovable.
                let sp_writeback = (w >> 16) & 15 == 13
                    && (w & (1 << 24) == 0 || w & (1 << 21) != 0)
                    && (w & 0x0c000000 == 0x04000000 || w & 0x0e000090 == 0x00000090);
                if sp_writeback
                    || (w & 0x0e0f0000 == 0x080d0000)
                    || (w & 0x0c000000 == 0 && (w >> 12) & 15 == 13)
                    || (w & 0x0c100000 == 0x04100000 && (w >> 12) & 15 == 13)
                {
                    return None;
                }
            }
            if w & 0x0e000000 == 0x0a000000 || w & 0x0ffffff0 == 0x012fff30 {
                branched = true;
            }
        }
        if depth > 65536 { None } else { Some(depth) }
    }
    let mut chain = [0; 12];
    chain[0] = lr;
    let mut n = 1;
    while n < chain.len() && sp & 3 == 0 {
        let Some(pc) = callsite(chain[n - 1], &mut read) else {
            break;
        };
        let Some(depth) = frame(pc, &mut read) else {
            break;
        };
        let Some(top) = sp.checked_add(depth) else {
            break;
        };
        if top <= sp {
            break;
        }
        let Some(saved) = top.checked_sub(4).and_then(&mut read) else {
            break;
        };
        if callsite(saved, &mut read).is_none() {
            break;
        }
        chain[n] = saved;
        n += 1;
        sp = top;
    }
    (chain, n)
}
#[cfg(test)]
mod arm_tests {
    use super::*;
    #[test]
    fn unwind_fixed_frames_without_frame_pointers() {
        let read = |a| match a {
            0x1000 => Some(0xe92d4010), // push {r4,lr}
            0x1004 => Some(0xe24dd010), // sub sp,sp,#16
            0x1008 => Some(0xeb000000), // bl
            0x2000 => Some(0xe92d4010),
            0x2004 => Some(0xeb000000),
            0x8014 => Some(0x2008), // saved LR in inner caller's frame
            0x801c => Some(0),
            _ => None,
        };
        let (out, n) = callers_arm(0x100c, 0x8000, read);
        assert_eq!(&out[..n], &[0x100c, 0x2008]);
        let (out, n) = callers_arm(0x100d, 0x8000, read);
        assert_eq!(&out[..n], &[0x100d]);
        let bad = |a| {
            if a == 0x1004 {
                Some(0xe1a0d000)
            } else {
                read(a)
            }
        }; // mov sp,r0
        assert_eq!(callers_arm(0x100c, 0x8000, bad).1, 1);
        for instruction in [0xe48d0004, 0xe12fff1e] {
            // post-index STR; preceding return
            let changed = |a| {
                if a == 0x1004 {
                    Some(instruction)
                } else {
                    read(a)
                }
            };
            assert_eq!(callers_arm(0x100c, 0x8000, changed).1, 1);
        }
    }
}
