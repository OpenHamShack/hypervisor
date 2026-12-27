//! A minimal JSON reader, for `fw_try`'s `summary.json` only.
//!
//! Decision: hand-rolled, not `serde_json`. `golden.rs` already states the
//! house rule for exactly this situation ("no serde, no external crate")
//! for its own text format; `summary.json` is a small, fixed, well-known
//! shape (`tools/fw_try`'s `write_summary`/`json.dumps`), so pulling in a
//! general-purpose dependency for it is the same kind of over-reach. This
//! is real JSON (object/array/string-with-escapes/number/bool/null) — just
//! without derive macros or a crate — so it stays correct if the schema
//! grows fields this reader does not look at.

use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Value>),
    Obj(BTreeMap<String, Value>),
}

impl Value {
    pub fn parse(s: &str) -> Result<Value, String> {
        let mut p = Parser {
            b: s.as_bytes(),
            i: 0,
        };
        p.skip_ws();
        let v = p.value()?;
        p.skip_ws();
        if p.i != p.b.len() {
            return Err(format!("trailing data at byte {}", p.i));
        }
        Ok(v)
    }

    /// Field access on an object; `None` on any other shape (including a
    /// missing key), so callers write one `ok_or_else` per required field
    /// rather than threading a type error through every step.
    pub fn get(&self, key: &str) -> Option<&Value> {
        match self {
            Value::Obj(m) => m.get(key),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_arr(&self) -> Option<&[Value]> {
        match self {
            Value::Arr(a) => Some(a),
            _ => None,
        }
    }
    pub fn as_obj(&self) -> Option<&BTreeMap<String, Value>> {
        match self {
            Value::Obj(m) => Some(m),
            _ => None,
        }
    }
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<u8> {
        self.b.get(self.i).copied()
    }
    fn skip_ws(&mut self) {
        while matches!(self.peek(), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            self.i += 1;
        }
    }
    fn expect(&mut self, c: u8) -> Result<(), String> {
        if self.peek() == Some(c) {
            self.i += 1;
            Ok(())
        } else {
            Err(format!(
                "expected {:?} at byte {}, found {:?}",
                c as char,
                self.i,
                self.peek().map(|b| b as char)
            ))
        }
    }
    fn lit(&mut self, s: &str) -> Result<(), String> {
        if self.b[self.i..].starts_with(s.as_bytes()) {
            self.i += s.len();
            Ok(())
        } else {
            Err(format!("expected `{s}` at byte {}", self.i))
        }
    }
    fn value(&mut self) -> Result<Value, String> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.object(),
            Some(b'[') => self.array(),
            Some(b'"') => Ok(Value::Str(self.string()?)),
            Some(b't') => {
                self.lit("true")?;
                Ok(Value::Bool(true))
            }
            Some(b'f') => {
                self.lit("false")?;
                Ok(Value::Bool(false))
            }
            Some(b'n') => {
                self.lit("null")?;
                Ok(Value::Null)
            }
            Some(c) if c == b'-' || c.is_ascii_digit() => self.number(),
            other => Err(format!(
                "unexpected {:?} at byte {}",
                other.map(|b| b as char),
                self.i
            )),
        }
    }
    fn object(&mut self) -> Result<Value, String> {
        self.expect(b'{')?;
        let mut m = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.i += 1;
            return Ok(Value::Obj(m));
        }
        loop {
            self.skip_ws();
            let k = self.string()?;
            self.skip_ws();
            self.expect(b':')?;
            let v = self.value()?;
            m.insert(k, v);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.i += 1;
                }
                Some(b'}') => {
                    self.i += 1;
                    break;
                }
                other => {
                    return Err(format!(
                        "expected `,` or `}}` at byte {}, found {:?}",
                        self.i,
                        other.map(|b| b as char)
                    ))
                }
            }
        }
        Ok(Value::Obj(m))
    }
    fn array(&mut self) -> Result<Value, String> {
        self.expect(b'[')?;
        let mut a = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.i += 1;
            return Ok(Value::Arr(a));
        }
        loop {
            let v = self.value()?;
            a.push(v);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.i += 1;
                }
                Some(b']') => {
                    self.i += 1;
                    break;
                }
                other => {
                    return Err(format!(
                        "expected `,` or `]` at byte {}, found {:?}",
                        self.i,
                        other.map(|b| b as char)
                    ))
                }
            }
        }
        Ok(Value::Arr(a))
    }
    fn string(&mut self) -> Result<String, String> {
        self.expect(b'"')?;
        let mut s = String::new();
        loop {
            match self.peek() {
                None => return Err("unterminated string".into()),
                Some(b'"') => {
                    self.i += 1;
                    break;
                }
                Some(b'\\') => {
                    self.i += 1;
                    match self.peek() {
                        Some(b'"') => {
                            s.push('"');
                            self.i += 1;
                        }
                        Some(b'\\') => {
                            s.push('\\');
                            self.i += 1;
                        }
                        Some(b'/') => {
                            s.push('/');
                            self.i += 1;
                        }
                        Some(b'n') => {
                            s.push('\n');
                            self.i += 1;
                        }
                        Some(b't') => {
                            s.push('\t');
                            self.i += 1;
                        }
                        Some(b'r') => {
                            s.push('\r');
                            self.i += 1;
                        }
                        Some(b'b') => {
                            s.push('\u{8}');
                            self.i += 1;
                        }
                        Some(b'f') => {
                            s.push('\u{c}');
                            self.i += 1;
                        }
                        Some(b'u') => {
                            self.i += 1;
                            if self.i + 4 > self.b.len() {
                                return Err("truncated \\u escape".into());
                            }
                            let hex = std::str::from_utf8(&self.b[self.i..self.i + 4])
                                .map_err(|e| e.to_string())?;
                            let cp = u32::from_str_radix(hex, 16).map_err(|e| e.to_string())?;
                            self.i += 4;
                            if let Some(c) = char::from_u32(cp) {
                                s.push(c);
                            }
                        }
                        other => {
                            return Err(format!(
                                "bad escape {:?} at byte {}",
                                other.map(|b| b as char),
                                self.i
                            ))
                        }
                    }
                }
                Some(_) => {
                    let start = self.i;
                    let len = utf8_len(self.b[self.i]);
                    self.i = (self.i + len).min(self.b.len());
                    s.push_str(
                        std::str::from_utf8(&self.b[start..self.i]).map_err(|e| e.to_string())?,
                    );
                }
            }
        }
        Ok(s)
    }
    fn number(&mut self) -> Result<Value, String> {
        let start = self.i;
        if self.peek() == Some(b'-') {
            self.i += 1;
        }
        while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
            self.i += 1;
        }
        if self.peek() == Some(b'.') {
            self.i += 1;
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.i += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.i += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.i += 1;
            }
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.i += 1;
            }
        }
        let s = std::str::from_utf8(&self.b[start..self.i]).map_err(|e| e.to_string())?;
        s.parse::<f64>().map(Value::Num).map_err(|e| e.to_string())
    }
}

fn utf8_len(b: u8) -> usize {
    if b & 0x80 == 0 {
        1
    } else if b & 0xE0 == 0xC0 {
        2
    } else if b & 0xF0 == 0xE0 {
        3
    } else {
        4
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_nested_objects_arrays_and_scalars() {
        let v = Value::parse(
            r#"{"radio": "ic9700", "lcd": {"a": "ab12", "b": null}, "civ": [{"ask": "03", "answer": ["fe fe e0 a2 03 fd"]}], "landmarks": {"crash": false}, "n": -1.5e2}"#,
        )
        .unwrap();
        assert_eq!(v.get("radio").and_then(Value::as_str), Some("ic9700"));
        assert_eq!(
            v.get("lcd").and_then(|l| l.get("a")).and_then(Value::as_str),
            Some("ab12")
        );
        assert_eq!(v.get("lcd").and_then(|l| l.get("b")), Some(&Value::Null));
        let civ = v.get("civ").and_then(Value::as_arr).unwrap();
        assert_eq!(civ.len(), 1);
        assert_eq!(civ[0].get("ask").and_then(Value::as_str), Some("03"));
        assert_eq!(
            v.get("landmarks")
                .and_then(|l| l.get("crash"))
                .and_then(Value::as_bool),
            Some(false)
        );
        assert_eq!(v.get("n"), Some(&Value::Num(-150.0)));
    }

    #[test]
    fn string_escapes_round_trip() {
        let v = Value::parse(r#""a\n\tb\"c\\d""#).unwrap();
        assert_eq!(v.as_str(), Some("a\n\tb\"c\\d"));
    }

    #[test]
    fn trailing_garbage_and_truncated_input_are_errors_not_panics() {
        assert!(Value::parse(r#"{"a":1} garbage"#).is_err());
        assert!(Value::parse(r#"{"a":"#).is_err());
        assert!(Value::parse(r#"{"a": "unterminated"#).is_err());
    }

    #[test]
    fn missing_fields_are_none_not_a_panic() {
        let v = Value::parse(r#"{"a": 1}"#).unwrap();
        assert_eq!(v.get("b"), None);
        assert_eq!(v.get("a").and_then(Value::as_str), None);
    }
}
