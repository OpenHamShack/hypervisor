//! Bounded ASCII editor, independent of drawing and hardware. No Debug for text.
use crate::flat::Rect;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Byte(u8),
    Shift,
    Symbols,
    Backspace,
    Space,
    Accept,
    Cancel,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Changed,
    Accept,
    Cancel,
    Full,
}
pub const KEYS: usize = 50;
pub struct Keyboard {
    bytes: [u8; 192],
    len: usize,
    limit: usize,
    pub secret: bool,
    pub shift: bool,
    pub symbols: bool,
}
impl Keyboard {
    pub fn new(initial: &[u8], limit: usize, secret: bool) -> Self {
        let mut k = Self {
            bytes: [0; 192],
            len: 0,
            limit: limit.min(192),
            secret,
            shift: false,
            symbols: false,
        };
        for b in initial {
            if k.len < k.limit && (32..=126).contains(b) {
                k.bytes[k.len] = *b;
                k.len += 1;
            }
        }
        k
    }
    pub fn value(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
    pub fn visible(&self, out: &mut [u8; 192]) -> usize {
        out.fill(0);
        if self.secret {
            out[..self.len].fill(b'*');
        } else {
            out[..self.len].copy_from_slice(self.value());
        }
        self.len
    }
    pub fn key(&self, i: usize) -> Key {
        if i >= 40 {
            return match i {
                40 => Key::Shift,
                41 => Key::Symbols,
                42..=46 => Key::Space,
                47 => Key::Backspace,
                48 => Key::Cancel,
                _ => Key::Accept,
            };
        }
        let letters = b"1234567890qwertyuiopasdfghjkl-zxcvbnm,.?";
        let symbols = b"!@#$%^&*()[]{}<>/\\|~_+=:;\"'`.,?-0123456789";
        let b = if self.symbols {
            symbols.get(i).copied().unwrap_or(b' ')
        } else {
            letters.get(i).copied().unwrap_or(b' ')
        };
        Key::Byte(if self.shift {
            b.to_ascii_uppercase()
        } else {
            b
        })
    }
    pub fn press(&mut self, key: Key) -> Event {
        match key {
            Key::Accept => return Event::Accept,
            Key::Cancel => {
                self.clear();
                return Event::Cancel;
            }
            Key::Shift => self.shift = !self.shift,
            Key::Symbols => self.symbols = !self.symbols,
            Key::Backspace => {
                if self.len > 0 {
                    self.len -= 1;
                    self.bytes[self.len] = 0;
                }
            }
            Key::Space | Key::Byte(_) => {
                let b = if let Key::Byte(b) = key { b } else { b' ' };
                if self.len == self.limit {
                    return Event::Full;
                }
                if (32..=126).contains(&b) {
                    self.bytes[self.len] = b;
                    self.len += 1;
                }
            }
        }
        Event::Changed
    }
    pub fn clear(&mut self) {
        self.bytes.fill(0);
        self.len = 0;
    }
}
impl Drop for Keyboard {
    fn drop(&mut self) {
        self.clear();
    }
}
pub fn rect(display: (u32, u32), i: usize) -> Rect {
    let (w, h) = display;
    let gap = 4 * h / 480;
    let top = 160 * h / 480;
    let row = (h - top - 8 * gap) / 5;
    let col = (w - 11 * gap) / 10;
    Rect {
        x: gap + (i % 10) as u32 * (col + gap),
        y: top + (i / 10) as u32 * (row + gap),
        w: col,
        h: row,
    }
}
pub fn at(display: (u32, u32), x: u32, y: u32) -> Option<usize> {
    (0..KEYS).find(|i| rect(display, *i).contains(x, y))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn input_shift_symbols_masking_and_bounds() {
        let mut k = Keyboard::new(b"", 5, true);
        k.press(Key::Byte(b'a'));
        k.press(Key::Shift);
        assert_eq!(k.key(10), Key::Byte(b'Q'));
        k.press(k.key(10));
        k.press(Key::Symbols);
        k.press(k.key(0));
        k.press(Key::Space);
        k.press(Key::Byte(b'7'));
        assert_eq!(k.press(Key::Byte(b'8')), Event::Full);
        let mut visible = [0; 192];
        assert_eq!(k.visible(&mut visible), 5);
        assert_eq!(&visible[..5], b"*****");
        assert_eq!(k.value(), b"aQ! 7");
        k.press(Key::Backspace);
        assert_eq!(k.value(), b"aQ! ");
        assert_eq!(k.press(Key::Accept), Event::Accept);
        assert_eq!(k.press(Key::Cancel), Event::Cancel);
        assert!(k.value().is_empty());
    }
    #[test]
    fn keys_are_large_and_hits_match() {
        for i in 0..KEYS {
            let r = rect((800, 480), i);
            assert!(r.w >= 60 && r.h >= 48);
            assert_eq!(at((800, 480), r.x + r.w / 2, r.y + r.h / 2), Some(i));
        }
    }
}
