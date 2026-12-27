//! Bounded metadata JSON, independent of field order and whitespace.
use alloc::{string::String, vec::Vec};

#[derive(Debug)]
pub enum Value {
    Object(Vec<(String, Value)>),
    Array(Vec<Value>),
    String(String),
    Number(f64),
    Other,
}
impl Value {
    pub fn get(&self, key: &str) -> Option<&Value> {
        match self {
            Self::Object(v) => v.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
    pub fn number(&self) -> Option<f64> {
        match self {
            Self::Number(n) if n.is_finite() => Some(*n),
            _ => None,
        }
    }
    pub fn string(&self) -> Option<&str> {
        match self {
            Self::String(s) => Some(s),
            _ => None,
        }
    }
    pub fn array(&self) -> Option<&[Value]> {
        match self {
            Self::Array(v) => Some(v),
            _ => None,
        }
    }
}
struct Parser<'a> {
    b: &'a [u8],
    at: usize,
    nodes: usize,
}
impl Parser<'_> {
    fn white(&mut self) {
        while self.b.get(self.at).is_some_and(u8::is_ascii_whitespace) {
            self.at += 1;
        }
    }
    fn take(&mut self) -> Result<u8, &'static str> {
        let b = *self.b.get(self.at).ok_or("truncated JSON")?;
        self.at += 1;
        Ok(b)
    }
    fn hex4(&mut self) -> Result<u32, &'static str> {
        let mut n = 0;
        for _ in 0..4 {
            n = n * 16
                + (self.take()? as char)
                    .to_digit(16)
                    .ok_or("bad JSON escape")?;
        }
        Ok(n)
    }
    fn string(&mut self) -> Result<String, &'static str> {
        let mut s = String::new();
        let mut start = self.at;
        loop {
            let b = self.take()?;
            if b == b'"' || b == b'\\' {
                s.push_str(
                    core::str::from_utf8(&self.b[start..self.at - 1])
                        .map_err(|_| "JSON is not UTF-8")?,
                );
                if b == b'"' {
                    return Ok(s);
                }
                let c = match self.take()? {
                    b'"' => '"',
                    b'\\' => '\\',
                    b'/' => '/',
                    b'b' => '\x08',
                    b'f' => '\x0c',
                    b'n' => '\n',
                    b'r' => '\r',
                    b't' => '\t',
                    b'u' => {
                        let mut n = self.hex4()?;
                        if (0xd800..=0xdbff).contains(&n) {
                            if self.take()? != b'\\' || self.take()? != b'u' {
                                return Err("bad JSON surrogate");
                            }
                            let lo = self.hex4()?;
                            if !(0xdc00..=0xdfff).contains(&lo) {
                                return Err("bad JSON surrogate");
                            }
                            n = 0x10000 + ((n - 0xd800) << 10) + lo - 0xdc00;
                        }
                        char::from_u32(n).ok_or("bad JSON Unicode")?
                    }
                    _ => return Err("bad JSON escape"),
                };
                s.push(c);
                start = self.at;
            } else if b < 32 {
                return Err("JSON control character");
            }
        }
    }
    fn value(&mut self, depth: u8) -> Result<Value, &'static str> {
        self.nodes += 1;
        if depth > 16 || self.nodes > 8192 {
            return Err("metadata JSON too complex");
        }
        self.white();
        Ok(match self.take()? {
            b'"' => Value::String(self.string()?),
            b'{' => {
                let mut v = Vec::new();
                self.white();
                if self.b.get(self.at) == Some(&b'}') {
                    self.at += 1;
                    return Ok(Value::Object(v));
                }
                loop {
                    self.white();
                    if self.take()? != b'"' {
                        return Err("JSON key expected");
                    }
                    let k = self.string()?;
                    if v.iter().any(|(old, _)| old == &k) {
                        return Err("duplicate JSON key");
                    }
                    self.white();
                    if self.take()? != b':' {
                        return Err("JSON colon expected");
                    }
                    v.push((k, self.value(depth + 1)?));
                    self.white();
                    match self.take()? {
                        b'}' => break,
                        b',' => {}
                        _ => return Err("JSON comma expected"),
                    }
                }
                Value::Object(v)
            }
            b'[' => {
                let mut v = Vec::new();
                self.white();
                if self.b.get(self.at) == Some(&b']') {
                    self.at += 1;
                    return Ok(Value::Array(v));
                }
                loop {
                    v.push(self.value(depth + 1)?);
                    self.white();
                    match self.take()? {
                        b']' => break,
                        b',' => {}
                        _ => return Err("JSON comma expected"),
                    }
                }
                Value::Array(v)
            }
            b'-' | b'0'..=b'9' => {
                let start = self.at - 1;
                while self
                    .b
                    .get(self.at)
                    .is_some_and(|b| b.is_ascii_digit() || b".eE+-".contains(b))
                {
                    self.at += 1;
                }
                let n: f64 = core::str::from_utf8(&self.b[start..self.at])
                    .unwrap()
                    .parse()
                    .map_err(|_| "bad JSON number")?;
                if !n.is_finite() {
                    return Err("nonfinite JSON number");
                }
                Value::Number(n)
            }
            b'n' => {
                self.literal(b"ull")?;
                Value::Other
            }
            b't' => {
                self.literal(b"rue")?;
                Value::Other
            }
            b'f' => {
                self.literal(b"alse")?;
                Value::Other
            }
            _ => return Err("bad JSON value"),
        })
    }
    fn literal(&mut self, s: &[u8]) -> Result<(), &'static str> {
        for &b in s {
            if self.take()? != b {
                return Err("bad JSON literal");
            }
        }
        Ok(())
    }
}
pub fn parse(b: &[u8]) -> Result<Value, &'static str> {
    let mut p = Parser { b, at: 0, nodes: 0 };
    let v = p.value(0)?;
    p.white();
    if p.at != b.len() {
        return Err("trailing JSON");
    }
    Ok(v)
}
