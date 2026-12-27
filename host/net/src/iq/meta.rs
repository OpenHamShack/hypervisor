//! Recording containers. No recorder implementation is used: RIFF chunk
//! framing, the documented SigMF core fields, and a custom schema-1 sidecar.
use super::json::{self, Value};
use alloc::string::String;

pub type Result<T> = core::result::Result<T, &'static str>;
pub const MAX_RATE: u32 = 200_000;
pub const META_LIMIT: usize = 64 << 10;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Encoding {
    U8,
    I16,
    F32,
}
impl Encoding {
    pub fn bytes(self) -> usize {
        match self {
            Self::U8 => 2,
            Self::I16 => 4,
            Self::F32 => 8,
        }
    }
    pub fn decode(self, b: &[u8]) -> [i32; 2] {
        match self {
            Self::U8 => [(b[0] as i32 - 128) << 8, (b[1] as i32 - 128) << 8],
            Self::I16 => [
                i16::from_le_bytes([b[0], b[1]]) as i32,
                i16::from_le_bytes([b[2], b[3]]) as i32,
            ],
            Self::F32 => [0, 4].map(|p| {
                let x = f32::from_le_bytes(b[p..p + 4].try_into().unwrap());
                if x.is_finite() {
                    (x.clamp(-1.0, 1.0) * 32767.0) as i32
                } else {
                    0
                }
            }),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Metadata {
    pub centre: i64,
    pub rate: u32,
    pub encoding: Encoding,
    pub offset: u64,
    pub bytes: u64,
}
impl Metadata {
    pub fn samples(self) -> u64 {
        self.bytes / self.encoding.bytes() as u64
    }
    pub fn playable(self) -> Result<()> {
        // The DD path sends original I/Q to SCIF6's modem, without the
        // voice chain's decimators. Keep its wider input specific to 23 cm.
        if (512_000..=2_048_000).contains(&self.rate)
            && (1_240_000_000..=1_300_000_000).contains(&self.centre) {
            return Ok(());
        }
        if self.rate > MAX_RATE {
            return Err(
                "too fast: implementation limit 200000 samples/s; Pi throughput unmeasured",
            );
        }
        let mut divisor = 1;
        while self.rate / divisor > 25_000 {
            divisor *= 2;
        }
        if !self.rate.is_multiple_of(divisor) {
            return Err("sample rate needs fractional decimation (unsupported)");
        }
        Ok(())
    }
}
pub trait ReadAt {
    fn len(&self) -> u64;
    fn read(&mut self, offset: u64, out: &mut [u8]) -> Result<()>;
}
fn u16at(b: &[u8], p: usize) -> u16 {
    u16::from_le_bytes(b[p..p + 2].try_into().unwrap())
}
fn u32at(b: &[u8], p: usize) -> u32 {
    u32::from_le_bytes(b[p..p + 4].try_into().unwrap())
}
fn u64at(b: &[u8], p: usize) -> u64 {
    u64::from_le_bytes(b[p..p + 8].try_into().unwrap())
}
fn rate(n: f64) -> Result<u32> {
    if !n.is_finite() || !(8000.0..=100_000_000.0).contains(&n) || n != n as u32 as f64 {
        return Err("sample rate must be an integer from 8000 to 100000000 Hz");
    }
    Ok(n as u32)
}
fn frequency(n: f64) -> Result<i64> {
    if !n.is_finite() || !(1.0..=100_000_000_000.0).contains(&n) {
        return Err("invalid centre frequency");
    }
    Ok(n as i64)
}
fn number(v: &Value, k: &str) -> Result<f64> {
    v.get(k)
        .and_then(Value::number)
        .ok_or("missing numeric metadata field")
}

/// Match the actual basename, never assume every WAV in a folder belongs
/// to the sidecar. Its rate must agree with the WAV's fmt chunk.
pub fn sidecar(b: &[u8], basename: &str) -> Result<Option<(i64, u32)>> {
    let v = json::parse(b)?;
    if number(&v, "schema")? != 1.0 {
        return Err("unsupported meta.json schema");
    }
    let files = v
        .get("files")
        .and_then(Value::array)
        .ok_or("meta.json files missing")?;
    if !files
        .iter()
        .any(|f| f.get("name").and_then(Value::string) == Some(basename))
    {
        return Ok(None);
    }
    if v.get("format").and_then(Value::string) != Some("wav IQ") {
        return Err("meta.json is not wav IQ");
    }
    Ok(Some((
        frequency(number(&v, "centre_hz")?)?,
        rate(number(&v, "sample_rate")?)?,
    )))
}

/// Explicit Hz/kHz tokens (SDRconnect_IQ_..._14074000HZ.wav,
/// HDSDR ..._14074kHz_RF.wav, SDR# ..._14074000Hz_AF.wav).
pub fn filename_frequency(path: &str) -> Option<i64> {
    let name = path.rsplit('/').next()?;
    let b = name.as_bytes();
    let mut found = None;
    for at in 0..b.len() {
        if !b[at].is_ascii_digit()
            || at > 0 && (b[at - 1].is_ascii_alphanumeric() || b[at - 1] == b'.')
        {
            continue;
        }
        let mut end = at;
        while end < b.len() && (b[end].is_ascii_digit() || b[end] == b'.') {
            end += 1;
        }
        let unit = if b
            .get(end..end + 3)
            .is_some_and(|s| s.eq_ignore_ascii_case(b"khz"))
        {
            Some((1000.0, 3))
        } else if b
            .get(end..end + 2)
            .is_some_and(|s| s.eq_ignore_ascii_case(b"hz"))
        {
            Some((1.0, 2))
        } else {
            None
        };
        let Some((scale, len)) = unit else { continue };
        if b.get(end + len).is_some_and(u8::is_ascii_alphanumeric) {
            continue;
        }
        let n: f64 = name[at..end].parse().ok()?;
        let f = frequency(n * scale).ok()?;
        if found.is_some_and(|old| old != f) {
            return None;
        }
        found = Some(f);
    }
    found
}

pub fn wav(r: &mut impl ReadAt, path: &str, side: Option<(i64, u32)>) -> Result<Metadata> {
    let mut head = [0; 12];
    r.read(0, &mut head)?;
    let rf64 = &head[..4] == b"RF64";
    if (!rf64 && &head[..4] != b"RIFF") || &head[8..] != b"WAVE" {
        return Err("not a little-endian RIFF/RF64 WAVE");
    }
    let mut limit = if rf64 {
        r.len()
    } else {
        u32at(&head, 4) as u64 + 8
    };
    if limit > r.len() || limit < 12 {
        return Err("truncated RIFF");
    }
    let (mut fmt, mut data, mut centre, mut big_data) = (None, None, None, None);
    let mut at = 12u64;
    let mut chunks = 0;
    while at.checked_add(8).is_some_and(|end| end <= limit) {
        chunks += 1;
        if chunks > 4096 {
            return Err("too many WAV chunks");
        }
        let mut h = [0; 8];
        r.read(at, &mut h)?;
        let mut len = u32at(&h, 4) as u64;
        if &h[..4] == b"data" && len == u32::MAX as u64 && rf64 {
            len = big_data.ok_or("RF64 lacks ds64")?;
        }
        let pos = at + 8;
        let end = pos.checked_add(len).ok_or("WAV size overflow")?;
        if end > limit {
            return Err("truncated WAV chunk");
        }
        match &h[..4] {
            b"ds64" if rf64 => {
                if len < 28 {
                    return Err("short ds64");
                }
                let mut b = [0; 28];
                r.read(pos, &mut b)?;
                limit = u64at(&b, 0).checked_add(8).ok_or("RF64 size overflow")?;
                if limit > r.len() || limit < end {
                    return Err("truncated RF64");
                }
                big_data = Some(u64at(&b, 8));
            }
            b"fmt " => {
                if fmt.is_some() || len < 16 {
                    return Err("invalid WAV fmt");
                }
                let mut b = [0; 40];
                let n = (len as usize).min(b.len());
                r.read(pos, &mut b[..n])?;
                let mut tag = u16at(&b, 0);
                if tag == 0xfffe {
                    if n < 40
                        || u16at(&b, 16) < 22
                        || u16at(&b, 18) != u16at(&b, 14)
                        || b[26..40] != [0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71]
                    {
                        return Err("unsupported extensible WAV");
                    }
                    tag = u16at(&b, 24);
                }
                if u16at(&b, 2) != 2 {
                    return Err("WAV must have two channels (I, Q)");
                }
                let encoding = match (tag, u16at(&b, 14)) {
                    (1, 8) => Encoding::U8,
                    (1, 16) => Encoding::I16,
                    (3, 32) => Encoding::F32,
                    _ => return Err("WAV requires PCM8, PCM16 or float32 I/Q"),
                };
                let fs = rate(u32at(&b, 4) as f64)?;
                if u16at(&b, 12) as usize != encoding.bytes()
                    || u32at(&b, 8) as u64 != fs as u64 * encoding.bytes() as u64
                {
                    return Err("inconsistent WAV block alignment/rate");
                }
                fmt = Some((fs, encoding));
            }
            b"auxi" => {
                if len < 36 {
                    return Err("short auxi metadata");
                }
                let mut b = [0; 36];
                r.read(pos, &mut b)?;
                let f = frequency(u32at(&b, 32) as f64)?;
                if centre.is_some_and(|old| old != f) {
                    return Err("conflicting auxi frequencies");
                }
                centre = Some(f);
            }
            b"data" => {
                if data.is_some() {
                    return Err("multiple WAV data chunks unsupported");
                }
                data = Some((pos, len));
            }
            _ => {}
        }
        at = end.checked_add(len & 1).ok_or("WAV size overflow")?;
    }
    if at != limit {
        return Err("truncated WAV chunk header/padding");
    }
    let (fs, encoding) = fmt.ok_or("WAV fmt missing")?;
    let (offset, bytes) = data.ok_or("WAV data missing")?;
    if let Some((_, sr)) = side
        && sr != fs {
        return Err("meta.json sample rate disagrees with WAV");
    }
    let centre = side
        .map(|s| s.0)
        .or(centre)
        .or_else(|| filename_frequency(path))
        .ok_or("centre frequency missing (matching meta.json, auxi or Hz/kHz filename required)")?;
    if bytes == 0 || bytes % encoding.bytes() as u64 != 0 {
        return Err("empty or partial I/Q sample");
    }
    Ok(Metadata {
        centre,
        rate: fs,
        encoding,
        offset,
        bytes,
    })
}

pub fn sigmf(b: &[u8], bytes: u64) -> Result<Metadata> {
    let v = json::parse(b)?;
    let g = v.get("global").ok_or("SigMF global missing")?;
    let encoding = match g.get("core:datatype").and_then(Value::string) {
        Some("ci16_le") => Encoding::I16,
        Some("cf32_le") => Encoding::F32,
        _ => return Err("SigMF requires ci16_le or cf32_le"),
    };
    if g.get("core:offset").and_then(Value::number).unwrap_or(0.0) != 0.0
        || g.get("core:dataset").is_some()
    {
        return Err("SigMF external datasets/nonzero offsets unsupported");
    }
    let fs = rate(number(g, "core:sample_rate")?)?;
    let captures = v
        .get("captures")
        .and_then(Value::array)
        .ok_or("SigMF captures missing")?;
    if captures.len() != 1 {
        return Err("SigMF needs one capture (retunes unsupported)");
    }
    let c = &captures[0];
    if number(c, "core:sample_start")? != 0.0
        || c.get("core:header_bytes")
            .and_then(Value::number)
            .unwrap_or(0.0)
            != 0.0
    {
        return Err("SigMF capture must start at sample zero without headers");
    }
    let centre = frequency(number(c, "core:frequency")?)?;
    if bytes == 0 || !bytes.is_multiple_of(encoding.bytes() as u64) {
        return Err("empty or partial I/Q sample");
    }
    Ok(Metadata {
        centre,
        rate: fs,
        encoding,
        offset: 0,
        bytes,
    })
}
pub fn side_path(path: &str, file: &str) -> String {
    match path.rsplit_once('/') {
        Some((p, _)) => alloc::format!("{p}/{file}"),
        None => String::from(file),
    }
}
