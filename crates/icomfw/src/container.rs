//! The update file's outer shape: which radio it is for, where each sealed
//! domain lies, and whether every seal holds.
//!
//! An Icom RZ/A1-family `.dat` is a header, then one or more domains each
//! followed by its 16-byte MD5 seal, then a short trailer whose last two
//! bytes name the model. The header's first four bytes are a per-model
//! magic and its length words say how long each domain is. These are the
//! equations `tools/fw_image.py::container_domains` checks (written from
//! notes/fwtry.md and icom-emu's MIT container notes), applied here so the
//! emulator refuses a damaged download, or a file for another radio, before
//! decoding anything.
//!
//! Nothing here needs the KEY or reads a domain's contents.
use crate::Model;

/// One sealed domain: `len` bytes at file offset `start`, its seal right after.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    pub start: usize,
    pub len: usize,
}

pub(crate) struct Format {
    pub(crate) model: Model,
    pub(crate) magic: [u8; 4],
    /// The last two bytes of the file: the radio's model code.
    pub(crate) trailer: [u8; 2],
    /// Header length, which is also where the first domain starts.
    pub(crate) header: usize,
    /// Bytes after the last seal, trailer included.
    pub(crate) tail: usize,
    /// The header's unit-version fields from offset 4, as fixed widths.
    pub(crate) units: &'static [usize],
    /// Coded with stored-byte feedback (`crate::feedback`), not autokey.
    pub(crate) feedback: bool,
}

pub(crate) const FORMATS: [Format; 5] = [
    Format {
        model: Model::Ic705,
        magic: *b"D\0wU",
        trailer: [0x40, 0x75],
        header: 0x64,
        tail: 2,
        units: &[8, 8, 8, 4, 4, 4, 4],
        feedback: false,
    },
    Format {
        model: Model::Ic7300,
        magic: [0x33, 0x77, 0x66, 0x55],
        trailer: [0x37, 0x65],
        header: 0x2C,
        tail: 2,
        units: &[4, 4, 4],
        feedback: false,
    },
    Format {
        model: Model::Ic9700,
        magic: [0x33, 0x99, 0x11, 0x33],
        trailer: [0x39, 0x13],
        header: 0x38,
        tail: 18,
        units: &[8, 8, 4, 4],
        feedback: false,
    },
    Format {
        model: Model::Ic7610,
        magic: [0x33, 0x88, 0x66, 0x45],
        trailer: [0x38, 0x64],
        header: 0x34,
        tail: 10,
        units: &[8, 8, 4, 4],
        feedback: false,
    },
    // IC-7610 releases up to 1.06 end their magic in 0x44, from 1.10 in
    // 0x45. The headers are laid out alike (compared across every release
    // from 1.03 to 1.45); the domains are coded differently (feedback.rs).
    Format {
        model: Model::Ic7610,
        magic: [0x33, 0x88, 0x66, 0x44],
        trailer: [0x38, 0x64],
        header: 0x34,
        tail: 10,
        units: &[8, 8, 4, 4],
        feedback: true,
    },
];

/// The upper bound on an update this crate will look at; the largest
/// release held (an IC-7610) is about 14 MB.
pub const MAX_BYTES: usize = 96 << 20;

pub struct Container<'a> {
    pub model: Model,
    pub raw: &'a [u8],
    /// Header length: the first domain's offset, and the value every
    /// domain's autokey position counter starts from.
    pub header: usize,
    pub domains: Vec<Domain>,
    /// The header's unit-version fields, NUL padding removed; a field a
    /// release leaves empty (the IC-9700 J builds' region) is "".
    pub units: Vec<String>,
    /// Coded with stored-byte feedback (`crate::feedback`): the IC-7610's
    /// releases before 1.10.
    pub feedback: bool,
}

/// The layout, never the bytes (a failed test would print megabytes).
impl std::fmt::Debug for Container<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{} update, domains {:?}, units {:?}", self.model.label(), self.domains, self.units)
    }
}

pub fn word(raw: &[u8], at: usize) -> Result<usize, String> {
    raw.get(at..at + 4)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()) as usize)
        .ok_or_else(|| "the update file is truncated".into())
}

/// Just the model, from the magic and the trailer; `None` for anything
/// that is not one of the four radios' update files.
pub fn model_of(raw: &[u8]) -> Option<Model> {
    let f = FORMATS.iter().find(|f| raw.starts_with(&f.magic))?;
    raw.ends_with(&f.trailer).then_some(f.model)
}

/// The model from the first four bytes alone, for telling an update from a
/// flat flash image without reading the whole file. The trailer is checked
/// later, by `open`.
pub fn model_of_header(head: &[u8]) -> Option<Model> {
    FORMATS.iter().find(|f| head.starts_with(&f.magic)).map(|f| f.model)
}

/// Each radio's domain lengths, from its header. The 705 and 9700 carry
/// a second domain built from two length words (a pair of small programs
/// sealed together; zero-length in releases that omit them, sealed with
/// zeros), and the 7300 lists more sizes than it has domains.
pub(crate) fn lengths(model: Model, raw: &[u8]) -> Result<Vec<usize>, String> {
    let w = |at| word(raw, at);
    Ok(match model {
        Model::Ic705 => vec![w(0x38)?, w(0x44)? + w(0x4C)?, w(0x54)?, w(0x5C)?],
        Model::Ic7300 => vec![w(0x10)?, w(0x14)?, w(0x1C)?, w(0x24)?],
        Model::Ic9700 => vec![w(0x1C)?, w(0x20)? + w(0x28)?, w(0x30)?],
        Model::Ic7610 => vec![w(0x1C)?, w(0x20)?, w(0x2C)?],
    })
}

/// The main domain's one length each radio's flash layout is built
/// around; any other value is a format this crate has not seen.
fn main_len_ok(model: Model, len: usize) -> bool {
    match model {
        Model::Ic705 => len == 0x9C_0000,
        Model::Ic7300 => (0x1_0004..=0x40_0000).contains(&len),
        Model::Ic9700 => len == 0x80_0000,
        Model::Ic7610 => len == 0x40_0000,
    }
}

pub fn open(raw: &[u8]) -> Result<Container<'_>, String> {
    if raw.len() > MAX_BYTES {
        return Err("too large to be an Icom update file".into());
    }
    let format = FORMATS
        .iter()
        .find(|f| raw.starts_with(&f.magic) && raw.len() > f.header)
        .ok_or("not an IC-705, IC-7300, IC-9700 or IC-7610 firmware update file")?;
    let label = format.model.label();
    if !raw.ends_with(&format.trailer) {
        return Err(format!("starts like {label} firmware but does not end like it: a damaged or incomplete download?"));
    }
    let lengths = lengths(format.model, raw)?;
    if !main_len_ok(format.model, lengths[0]) {
        return Err(format!("an {label} update with an unfamiliar layout (main domain {:#x} bytes)", lengths[0]));
    }
    let mut domains = Vec::new();
    let mut pos = format.header;
    for (i, &len) in lengths.iter().enumerate() {
        let seal = pos.checked_add(len).filter(|&s| s + 16 <= raw.len());
        let seal = seal.ok_or_else(|| format!("{label} update is truncated (domain {i})"))?;
        let body = &raw[pos..seal];
        // A domain a release leaves out has length zero and an all-zero seal.
        let want = if len == 0 { [0; 16] } else { crate::md5::digest(body) };
        if raw[seal..seal + 16] != want {
            return Err(format!("{label} update fails its own integrity check (domain {i}): a damaged download?"));
        }
        domains.push(Domain { start: pos, len });
        pos = seal + 16;
    }
    if pos + format.tail != raw.len() {
        return Err(format!("{label} update's length does not match its header"));
    }
    let mut units = Vec::new();
    let mut at = 4;
    for &n in format.units {
        let field = &raw[at..at + n];
        let text = field.iter().take_while(|&&b| b != 0).map(|&b| b as char).collect();
        units.push(text);
        at += n;
    }
    Ok(Container { model: format.model, raw, header: format.header, domains, units, feedback: format.feedback })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::container as synthetic;

    #[test]
    fn every_radio_is_told_apart_by_magic_and_trailer() {
        for (model, main) in [
            (Model::Ic705, 0x9C_0000),
            (Model::Ic7300, 0x2_0000),
            (Model::Ic9700, 0x80_0000),
            (Model::Ic7610, 0x40_0000),
        ] {
            let raw = synthetic(model, &["1.23"], &[vec![0xA5; main], vec![], vec![7; 100]]);
            assert_eq!(model_of(&raw), Some(model));
            let c = open(&raw).unwrap_or_else(|e| panic!("{}: {e}", model.label()));
            assert_eq!(c.model, model);
            assert_eq!(c.domains[0], Domain { start: c.header, len: main });
            assert_eq!(c.domains[1].len, 0);
            assert_eq!(c.domains[2].len, 100);
            assert_eq!(c.units[0], "1.23");
            assert!(c.units[1..].iter().all(String::is_empty));
        }
    }

    #[test]
    fn early_ic7610_releases_open_under_their_own_magic() {
        let mut raw = synthetic(Model::Ic7610, &[], &[vec![1; 0x40_0000], vec![], vec![3; 64]]);
        raw[3] = 0x44;
        assert_eq!(model_of(&raw), Some(Model::Ic7610));
        assert_eq!(open(&raw).unwrap().domains[2].len, 64);
        raw[3] = 0x46;
        assert_eq!(model_of(&raw), None);
    }

    #[test]
    fn damage_anywhere_is_refused_with_a_reason() {
        let good = synthetic(Model::Ic7610, &[], &[vec![1; 0x40_0000], vec![2; 0x40_0000], vec![3; 64]]);
        assert!(open(&good).is_ok());
        let mut flipped = good.clone();
        flipped[0x40_0040] ^= 1;
        assert!(open(&flipped).unwrap_err().contains("integrity"));
        let short = &good[..good.len() - 1];
        assert!(open(short).unwrap_err().contains("does not end like it"));
        let mut longer = good[..good.len() - 2].to_vec();
        longer.extend([0, 0x38, 0x64]);
        assert!(open(&longer).unwrap_err().contains("length"));
        assert!(open(b"PK\x03\x04 not a dat").unwrap_err().contains("not an IC-705"));
        let odd = synthetic(Model::Ic9700, &[], &[vec![1; 0x1000]]);
        assert!(open(&odd).unwrap_err().contains("unfamiliar layout"));
    }
}
