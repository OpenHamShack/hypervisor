use core::fmt::{self, Write};

/// Fixed capacity instruction text. Formatting never allocates; capacity is
/// private so future decoders cannot accidentally bypass its UTF-8 invariant.
#[derive(Clone, Eq, PartialEq)]
pub struct Text {
    bytes: [u8; 256],
    len: u16,
}

impl Text {
    pub(crate) const fn new() -> Self {
        Self {
            bytes: [0; 256],
            len: 0,
        }
    }

    pub fn as_str(&self) -> &str {
        // Write accepts only complete UTF-8 strings and rejects overflow before
        // copying. Avoid unsafe even though all instruction fragments are ASCII.
        core::str::from_utf8(&self.bytes[..self.len as usize]).unwrap_or("")
    }

    pub(crate) fn push(&mut self, text: &str) {
        let _ = self.write_str(text);
    }

    pub(crate) fn mnemonic(&mut self, name: &str, s: bool, cond: u8) {
        self.push(name);
        if s {
            self.push("s");
        }
        self.push(match cond {
            0 => "eq",
            1 => "ne",
            2 => "cs",
            3 => "cc",
            4 => "mi",
            5 => "pl",
            6 => "vs",
            7 => "vc",
            8 => "hi",
            9 => "ls",
            10 => "ge",
            11 => "lt",
            12 => "gt",
            13 => "le",
            _ => "",
        });
    }

    pub(crate) fn reg(&mut self, reg: u32) {
        match reg {
            13 => self.push("sp"),
            14 => self.push("lr"),
            15 => self.push("pc"),
            _ => {
                let _ = write!(self, "r{reg}");
            }
        }
    }

    pub(crate) fn sep(&mut self) {
        self.push(", ");
    }

    pub(crate) fn imm(&mut self, value: u32, negative: bool) {
        self.push("#");
        if negative && value != 0 {
            self.push("-");
        }
        if value < 10 {
            let _ = write!(self, "{value}");
        } else {
            let _ = write!(self, "0x{value:x}");
        }
    }

    pub(crate) fn list(&mut self, mask: u32) {
        self.push("{");
        let mut first = true;
        for reg in 0..16 {
            if mask & (1 << reg) != 0 {
                if !first {
                    self.sep();
                }
                self.reg(reg);
                first = false;
            }
        }
        self.push("}");
    }

    pub(crate) fn literal(&mut self, addr: u32) {
        let _ = write!(self, " ; 0x{:04x}_{:04x}", addr >> 16, addr & 0xffff);
    }

    pub(crate) fn shift(&mut self, kind: u32, amount: u32) {
        if kind == 0 && amount == 0 {
            return;
        }
        self.sep();
        if kind == 3 && amount == 0 {
            self.push("rrx");
        } else {
            self.push(["lsl", "lsr", "asr", "ror"][kind as usize]);
            self.push(" ");
            self.imm(if amount == 0 { 32 } else { amount }, false);
        }
    }
}

impl Write for Text {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let start = self.len as usize;
        if text.len() > self.bytes.len() - start {
            return Err(fmt::Error);
        }
        self.bytes[start..start + text.len()].copy_from_slice(text.as_bytes());
        self.len += text.len() as u16;
        Ok(())
    }
}

impl fmt::Debug for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.as_str().fmt(f)
    }
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}
