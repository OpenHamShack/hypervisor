//! Small std-only RFC 8259 reader/writer; objects are sorted for Python's
//! json.dumps(indent=2, sort_keys=True, ensure_ascii=True) recipe encoding.
use crate::{Code, Result, err};
use std::{collections::BTreeMap, ops::Index};
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Null,
    Bool(bool),
    Number(String),
    String(String),
    Array(Vec<Value>),
    Object(BTreeMap<String, Value>),
}
impl Value {
    pub fn get(&self, k: &str) -> Option<&Value> {
        if let Self::Object(o) = self {
            o.get(k)
        } else {
            None
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        if let Self::String(s) = self {
            Some(s)
        } else {
            None
        }
    }
    pub fn as_u64(&self) -> Option<u64> {
        if let Self::Number(n) = self {
            n.parse().ok()
        } else {
            None
        }
    }
    pub fn as_i64(&self) -> Option<i64> {
        if let Self::Number(n) = self {
            n.parse().ok()
        } else {
            None
        }
    }
    pub fn as_bool(&self) -> Option<bool> {
        if let Self::Bool(b) = self {
            Some(*b)
        } else {
            None
        }
    }
    pub fn as_array(&self) -> Option<&Vec<Value>> {
        if let Self::Array(a) = self {
            Some(a)
        } else {
            None
        }
    }
    pub fn as_object(&self) -> Option<&BTreeMap<String, Value>> {
        if let Self::Object(o) = self {
            Some(o)
        } else {
            None
        }
    }
    pub fn is_null(&self) -> bool {
        matches!(self, Self::Null)
    }
}
impl Index<&str> for Value {
    type Output = Value;
    fn index(&self, k: &str) -> &Value {
        self.get(k).unwrap_or(&Value::Null)
    }
}
impl Index<usize> for Value {
    type Output = Value;
    fn index(&self, k: usize) -> &Value {
        self.as_array()
            .and_then(|a| a.get(k))
            .unwrap_or(&Value::Null)
    }
}
impl From<&str> for Value {
    fn from(s: &str) -> Self {
        Self::String(s.into())
    }
}
impl From<String> for Value {
    fn from(s: String) -> Self {
        Self::String(s)
    }
}
impl From<bool> for Value {
    fn from(v: bool) -> Self {
        Self::Bool(v)
    }
}
impl From<usize> for Value {
    fn from(v: usize) -> Self {
        Self::Number(v.to_string())
    }
}
impl From<u32> for Value {
    fn from(v: u32) -> Self {
        Self::Number(v.to_string())
    }
}
impl From<i32> for Value {
    fn from(v: i32) -> Self {
        Self::Number(v.to_string())
    }
}
impl From<Vec<Value>> for Value {
    fn from(v: Vec<Value>) -> Self {
        Self::Array(v)
    }
}
pub fn object(fields: Vec<(&str, Value)>) -> Value {
    Value::Object(fields.into_iter().map(|(k, v)| (k.into(), v)).collect())
}
#[macro_export]
macro_rules! obj { ($($k:literal : $v:expr),* $(,)?) => { $crate::json::object(vec![$(($k, $crate::json::Value::from($v))),*]) }; }
pub fn parse(raw: &[u8]) -> Result<Value> {
    let s = std::str::from_utf8(raw).map_err(|_| err(Code::E_RECIPE, "JSON must be UTF-8"))?;
    let mut p = Parser {
        b: s.as_bytes(),
        i: 0,
        depth: 0,
    };
    let v = p.value()?;
    p.ws();
    if p.i != p.b.len() {
        return Err(p.error());
    }
    Ok(v)
}
struct Parser<'a> {
    b: &'a [u8],
    i: usize,
    depth: usize,
}
impl Parser<'_> {
    fn error(&self) -> crate::Error {
        err(Code::E_RECIPE, format!("invalid JSON at byte {}", self.i))
    }
    fn ws(&mut self) {
        while self
            .b
            .get(self.i)
            .is_some_and(|b| matches!(b, b' ' | b'\n' | b'\r' | b'\t'))
        {
            self.i += 1
        }
    }
    fn take(&mut self, b: u8) -> bool {
        self.ws();
        if self.b.get(self.i) == Some(&b) {
            self.i += 1;
            true
        } else {
            false
        }
    }
    fn value(&mut self) -> Result<Value> {
        self.ws();
        if self.depth >= 64 {
            return Err(self.error());
        }
        self.depth += 1;
        let v = match self.b.get(self.i).copied() {
            Some(b'"') => Value::String(self.string()?),
            Some(b'{') => {
                self.i += 1;
                let mut o = BTreeMap::new();
                if !self.take(b'}') {
                    loop {
                        self.ws();
                        let k = self.string()?;
                        if !self.take(b':') {
                            return Err(self.error());
                        }
                        let v = self.value()?;
                        if o.insert(k, v).is_some() {
                            return Err(err(Code::E_RECIPE, "duplicate JSON key"));
                        }
                        if self.take(b'}') {
                            break;
                        }
                        if !self.take(b',') {
                            return Err(self.error());
                        }
                    }
                }
                Value::Object(o)
            }
            Some(b'[') => {
                self.i += 1;
                let mut a = Vec::new();
                if !self.take(b']') {
                    loop {
                        a.push(self.value()?);
                        if self.take(b']') {
                            break;
                        }
                        if !self.take(b',') {
                            return Err(self.error());
                        }
                    }
                }
                Value::Array(a)
            }
            Some(b'n') => {
                self.literal(b"null")?;
                Value::Null
            }
            Some(b't') => {
                self.literal(b"true")?;
                Value::Bool(true)
            }
            Some(b'f') => {
                self.literal(b"false")?;
                Value::Bool(false)
            }
            Some(b'-' | b'0'..=b'9') => {
                let start = self.i;
                if self.b[self.i] == b'-' {
                    self.i += 1
                }
                match self.b.get(self.i) {
                    Some(b'0') => self.i += 1,
                    Some(b'1'..=b'9') => {
                        self.i += 1;
                        self.digits()
                    }
                    _ => return Err(self.error()),
                }
                if self.b.get(self.i) == Some(&b'.') {
                    self.i += 1;
                    let j = self.i;
                    self.digits();
                    if j == self.i {
                        return Err(self.error());
                    }
                }
                if matches!(self.b.get(self.i), Some(b'e' | b'E')) {
                    self.i += 1;
                    if matches!(self.b.get(self.i), Some(b'+' | b'-')) {
                        self.i += 1
                    }
                    let j = self.i;
                    self.digits();
                    if j == self.i {
                        return Err(self.error());
                    }
                }
                Value::Number(std::str::from_utf8(&self.b[start..self.i]).unwrap().into())
            }
            _ => return Err(self.error()),
        };
        self.depth -= 1;
        Ok(v)
    }
    fn digits(&mut self) {
        while self.b.get(self.i).is_some_and(u8::is_ascii_digit) {
            self.i += 1
        }
    }
    fn literal(&mut self, s: &[u8]) -> Result<()> {
        if self.b.get(self.i..self.i + s.len()) != Some(s) {
            return Err(self.error());
        }
        self.i += s.len();
        Ok(())
    }
    fn codepoint(&mut self) -> Result<u32> {
        let s = self.b.get(self.i..self.i + 4).ok_or_else(|| self.error())?;
        if !s.iter().all(u8::is_ascii_hexdigit) {
            return Err(self.error());
        }
        let t = std::str::from_utf8(s).map_err(|_| self.error())?;
        let v = u32::from_str_radix(t, 16).map_err(|_| self.error())?;
        self.i += 4;
        Ok(v)
    }
    fn string(&mut self) -> Result<String> {
        if self.b.get(self.i) != Some(&b'"') {
            return Err(self.error());
        }
        self.i += 1;
        let mut out = String::new();
        loop {
            let b = *self.b.get(self.i).ok_or_else(|| self.error())?;
            self.i += 1;
            match b {
                b'"' => return Ok(out),
                0..=31 => return Err(self.error()),
                b'\\' => {
                    let e = *self.b.get(self.i).ok_or_else(|| self.error())?;
                    self.i += 1;
                    match e {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let mut v = self.codepoint()?;
                            if (0xd800..=0xdbff).contains(&v) {
                                self.literal(b"\\u")?;
                                let l = self.codepoint()?;
                                if !(0xdc00..=0xdfff).contains(&l) {
                                    return Err(self.error());
                                }
                                v = 0x10000 + ((v - 0xd800) << 10) + (l - 0xdc00)
                            }
                            out.push(char::from_u32(v).ok_or_else(|| self.error())?)
                        }
                        _ => return Err(self.error()),
                    }
                }
                32..=127 => out.push(b as char),
                _ => {
                    self.i -= 1;
                    let s = std::str::from_utf8(&self.b[self.i..]).map_err(|_| self.error())?;
                    let c = s.chars().next().unwrap();
                    out.push(c);
                    self.i += c.len_utf8()
                }
            }
        }
    }
}
pub fn pretty(v: &Value) -> String {
    let mut out = String::new();
    write(v, 0, &mut out);
    out.push('\n');
    out
}
fn quote(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            ' '..='~' => out.push(c),
            _ => {
                let mut buf = [0; 2];
                for x in c.encode_utf16(&mut buf) {
                    out.push_str(&format!("\\u{x:04x}"))
                }
            }
        }
    }
    out.push('"')
}
fn write(v: &Value, depth: usize, out: &mut String) {
    match v {
        Value::Null => out.push_str("null"),
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Number(n) => out.push_str(n),
        Value::String(s) => quote(s, out),
        Value::Array(a) => {
            out.push('[');
            for (i, v) in a.iter().enumerate() {
                if i > 0 {
                    out.push(',')
                }
                out.push('\n');
                out.push_str(&"  ".repeat(depth + 1));
                write(v, depth + 1, out)
            }
            if !a.is_empty() {
                out.push('\n');
                out.push_str(&"  ".repeat(depth))
            }
            out.push(']')
        }
        Value::Object(o) => {
            out.push('{');
            for (i, (k, v)) in o.iter().enumerate() {
                if i > 0 {
                    out.push(',')
                }
                out.push('\n');
                out.push_str(&"  ".repeat(depth + 1));
                quote(k, out);
                out.push_str(": ");
                write(v, depth + 1, out)
            }
            if !o.is_empty() {
                out.push('\n');
                out.push_str(&"  ".repeat(depth))
            }
            out.push('}')
        }
    }
}
