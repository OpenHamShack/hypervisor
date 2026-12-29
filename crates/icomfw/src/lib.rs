//! Icom's official firmware update, turned into what the PC emulator boots.
//!
//! A user downloads the update from Icom's website (a `.zip` holding one
//! `.dat`); the radio's own updater would decode it and write each part to
//! its chip. `import` does the same into memory: the main CPU's flash as a
//! flat image, laid out the way the radio's boot loader expects to find it,
//! plus whatever else the emulator loads beside it - the IC-705's FPGA
//! configuration flash, the IC-7610's display CPU program and its flash.
//! The EEPROM is not here: an update carries none, and the emulator starts
//! each radio's erased, as after a full reset (apps/emulator/README.md).
//!
//! Every byte comes from the user's file; this crate carries no firmware and
//! no firmware addresses. What it does carry is the container *format*:
//! header magics and length fields (`container`), where each radio's flash
//! puts the domains it decodes (below, each with its evidence), and SQ6EMM's
//! two coding stages (`sq6emm`, MIT, ported). The per-model autokey KEY is
//! not a constant here at all: it is read off the file's own erased padding.
pub mod container;
pub mod feedback;
pub mod md5;
pub mod sq6emm;
#[cfg(any(test, feature = "synthetic"))]
pub mod synthetic;

use container::Container;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    Ic705,
    Ic7300,
    Ic9700,
    Ic7610,
}

impl Model {
    pub fn label(self) -> &'static str {
        match self {
            Model::Ic705 => "IC-705",
            Model::Ic7300 => "IC-7300",
            Model::Ic9700 => "IC-9700",
            Model::Ic7610 => "IC-7610",
        }
    }
    /// The main CPU's physical flash part. The IC-7610's is 8 MiB
    /// (tools/fw_image.py's LAYOUTS); a host that maps a larger window pads
    /// it, erased, as the bus would read an absent part.
    pub fn flash_bytes(self) -> usize {
        match self {
            Model::Ic705 | Model::Ic9700 => 16 << 20,
            Model::Ic7300 | Model::Ic7610 => 8 << 20,
        }
    }
}

/// Everything the emulator loads for one release.
pub struct Images {
    /// The main CPU's flash, `model.flash_bytes()` long, erased where the
    /// update writes nothing.
    pub flash: Vec<u8>,
    /// IC-705: the FPGA/IF-DSP configuration flash (2 MiB). IC-7610: the
    /// RF FPGA's serial flash (`RF_FLASH` bytes), which opens with the
    /// FPGA's version record; `None` if its domain does not decode.
    pub fpga_flash: Option<Vec<u8>>,
    /// IC-7610: the display (SUB) CPU's application, expanded, which the
    /// emulator loads straight into SUB's RAM.
    pub sub_program: Option<Vec<u8>>,
    /// IC-7610: SUB's own flash (graphics, fonts), 8 MiB.
    pub sub_flash: Option<Vec<u8>>,
}

pub struct Release {
    pub model: Model,
    /// MD5 of the whole `.dat`, lower-case hex: what names this exact file.
    pub md5: String,
    /// The public version ("1.45"), from the main program's own version
    /// screen text; `None` if it cannot be found (the release still runs).
    pub version: Option<String>,
    /// 'E' (export) or 'J' (Japan) where the header says; the IC-7300 and
    /// IC-7610 publish one build for everyone.
    pub region: Option<char>,
    /// The header's unit-version fields, in order: what the radio's other
    /// chips must report for this main program to accept them.
    pub units: Vec<String>,
    /// IC-705: the WLAN module's firmware, PHY and NWP versions this main
    /// program was built against (`wlan_versions`); the header has no
    /// field for them. `None` elsewhere, or if not found.
    pub wlan_versions: Option<[u8; 12]>,
    pub images: Images,
}

/// The images are megabytes; a failed test's message needs only who it is.
impl std::fmt::Debug for Release {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{} {:?} {:?} ({})", self.model.label(), self.version, self.region, self.md5)
    }
}

/// The ARM reset-vector table every bootstrap here starts with, two
/// `LDR PC, [PC, #0x18]`: plain ARM encoding, how a correct decode is told
/// from a wrong one.
pub(crate) const ARM_VECTORS: [u8; 8] = [0x18, 0xF0, 0x9F, 0xE5, 0x18, 0xF0, 0x9F, 0xE5];
/// Each executable domain starts with a 64 KiB bootstrap whose last byte is
/// erased padding: the anchor its first feedback byte is recovered from.
pub(crate) const BOOTSTRAP: usize = 0x1_0000;

enum Anchor {
    /// The bootstrap's last byte is 0xFF; recover backwards from it.
    BootstrapEnd,
    /// The domain's first plain byte is 0xFF (an erased preamble).
    ErasedStart,
}

/// Decode one autokey domain. Every domain's position counter starts at the
/// header length, not at its own file offset: the IC-705's tail domains
/// decode with the counter at 0x64 (SQ6EMM's ic705_decode.py, "each MD5
/// domain restarts its counter"), and the IC-7610's display domain with
/// 0x34 (tools/ic7610_resources.py); both are their files' header lengths.
fn decode(c: &Container, index: usize, key: u8, anchor: Anchor) -> Result<Vec<u8>, String> {
    let d = c.domains[index];
    let stored = &c.raw[d.start..d.start + d.len];
    if c.feedback {
        return decode_feedback(c, index, stored);
    }
    let previous = match anchor {
        Anchor::BootstrapEnd => {
            let boot = stored.get(..BOOTSTRAP).ok_or("domain shorter than its bootstrap")?;
            sq6emm::feedback_before(boot, c.header, key, 0xFF)
        }
        Anchor::ErasedStart => {
            sq6emm::feedback_for_first(*stored.first().ok_or("empty domain")?, c.header, key, 0xFF)
        }
    };
    let plain = sq6emm::autokey_decode(stored, c.header, key, previous);
    if matches!(anchor, Anchor::BootstrapEnd) && plain[..8] != ARM_VECTORS {
        return Err(format!("domain {index} did not decode to a bootstrap"));
    }
    Ok(plain)
}

/// A domain of an early IC-7610 release (`feedback`), with its own KEY
/// from its bootstrap's padding. Its first byte is decoded against an
/// unknown preceding byte, so it is set from the bootstrap's shape: every
/// RZ/A1 bootstrap here opens with the same `ldr pc, [pc, #0x18]` twice
/// (all 76 later releases do; in these four every other byte of the
/// vectors already matches them), so byte 0 is byte 4.
fn decode_feedback(c: &Container, index: usize, stored: &[u8]) -> Result<Vec<u8>, String> {
    let key = feedback::derive_key(stored, c.header, BOOTSTRAP)
        .ok_or_else(|| format!("cannot decode this {} update (domain {index})", c.model.label()))?;
    let mut plain = feedback::decode(stored, c.header, key);
    if plain.len() < 8 {
        return Err(format!("domain {index} is shorter than a bootstrap"));
    }
    plain[0] = plain[4];
    if plain[..8] != ARM_VECTORS {
        return Err(format!("domain {index} did not decode to a bootstrap"));
    }
    Ok(plain)
}

/// The IC-7610's RF serial flash as this crate lays it out: the smallest
/// power of two that holds every release's image (1.45's is the largest
/// held, 0x7A8690 bytes), erased beyond it. The update does not say the
/// part's size and nothing here reads past the image, so a larger part
/// would change nothing.
pub const RF_FLASH: usize = 8 << 20;

/// The IC-7610's third domain, the RF FPGA's serial flash: one LZSS
/// stream, expanded to the length in the header word after the domain's
/// own (Main's updater reads both, notes/ic7610-images.md), coded like the
/// release's other domains. The flash opens with the FPGA's version
/// record, eight ASCII characters ("33801120" in 1.45), so the stream's
/// first byte is an LZSS flag byte of eight literals, 0xFF, in every
/// release held; that is the anchor, as an erased first byte is for the
/// IC-705's FPGA domain.
///
/// That anchor fixes the one unknown of an autokey release, the feedback
/// byte before the domain. A release coded with stored-byte feedback
/// (1.03 to 1.06) has a KEY per domain instead, which the other domains
/// read off their bootstraps' erased padding; this stream is packed and
/// has no such run, so each of the 256 KEYs is tried. A wrong one is told
/// from the right one by the stream itself: its first record must expand
/// to three ASCII digits, and only the right KEY makes the stream end
/// exactly where the header says it expands to its full length (one KEY of
/// 256 does in each of 1.03 to 1.06, and 1.06's flash is then
/// byte-identical to 1.10's, as their equal headers suggest).
fn rf_flash(c: &Container, key: u8) -> Result<Vec<u8>, String> {
    let d = c.domains[2];
    let stored = &c.raw[d.start..d.start + d.len];
    let expanded = container::word(c.raw, 0x30)?;
    if expanded > RF_FLASH || stored.is_empty() {
        return Err(format!("implausible RF flash length {expanded:#x}"));
    }
    let decode = |unknown: u8, stored: &[u8]| -> Vec<u8> {
        if c.feedback {
            let mut plain = feedback::decode(stored, c.header, unknown);
            plain[0] = 0xFF;
            plain
        } else {
            sq6emm::autokey_decode(stored, c.header, key, unknown)
        }
    };
    let candidates: Vec<u8> = if c.feedback {
        (0..=255).collect()
    } else {
        vec![sq6emm::feedback_for_first(stored[0], c.header, key, 0xFF)]
    };
    let head = &stored[..stored.len().min(64)];
    let mut found = None;
    for unknown in candidates {
        let opens_with_digits = sq6emm::lzss_decompress(&decode(unknown, head), 3)
            .is_ok_and(|(record, _)| record.iter().all(u8::is_ascii_digit));
        if !opens_with_digits {
            continue;
        }
        let Ok((image, used)) = sq6emm::lzss_decompress(&decode(unknown, stored), expanded) else { continue };
        if used == stored.len() {
            if found.is_some() {
                return Err("the RF flash decodes more than one way".into());
            }
            found = Some(image);
        }
    }
    let image = found.ok_or("the RF flash domain did not decode")?;
    let mut flash = erased(RF_FLASH);
    put(&mut flash, 0, &image);
    Ok(flash)
}

/// A program stored as `[packed length,] expanded length, LZSS stream` at
/// `at` in a decoded domain. `packed` says whether the packed length word
/// is there (the 705, 9700 and the 7610's display CPU have it; the 7300 and
/// the 7610's main CPU go straight to the expanded length).
fn program(domain: &[u8], at: usize, packed: bool) -> Result<Vec<u8>, String> {
    let (len_at, stream) = if packed { (at + 4, at + 8) } else { (at, at + 4) };
    let len = container::word(domain, len_at)?;
    if !(0x100..=16 << 20).contains(&len) {
        return Err(format!("implausible program length {len:#x}"));
    }
    let (image, _) = sq6emm::lzss_decompress(&domain[stream.min(domain.len())..], len)?;
    if image[..8] != ARM_VECTORS {
        return Err("a program did not expand to ARM code".into());
    }
    Ok(image)
}

/// The public version, from the version screen's "Ver" label, which every
/// radio here keeps NUL-terminated just before the version itself ("Ver\0"
/// "1.45\0"). The IC-705 keeps its label elsewhere; its own version is the
/// one "d.dd" string its program carries more than once (five times in
/// every release from J1.08 to E1.41, others once - icom-emu's
/// build_flash.py, MIT).
fn version(main: &[u8]) -> Option<String> {
    let is_version = |s: &[u8]| {
        s.len() == 4 && s[0].is_ascii_digit() && s[1] == b'.' && s[2].is_ascii_digit() && s[3].is_ascii_digit()
    };
    if let Some(at) = main.windows(4).position(|w| w == b"Ver\0") {
        let v = &main[at + 4..(at + 8).min(main.len())];
        if is_version(v) && main.get(at + 8) == Some(&0) {
            return Some(String::from_utf8_lossy(v).into());
        }
    }
    let mut counts = std::collections::HashMap::<&[u8], usize>::new();
    for w in main.windows(6) {
        if w[0] == 0 && w[5] == 0 && is_version(&w[1..5]) {
            *counts.entry(&w[1..5]).or_default() += 1;
        }
    }
    let (v, n) = counts.into_iter().max_by_key(|&(v, n)| (n, v))?;
    (n > 1).then(|| String::from_utf8_lossy(v).into())
}

/// The versions the IC-705's main program expects its WLAN module (a TI
/// SimpleLink network processor) to report, as the module reports them:
/// firmware, PHY and NWP, four bytes each, in SimpleLink's own version
/// record order. Every other unit's expected version is in the update's
/// header; the WLAN module's is not, and the update's WLAN part is the
/// module's service pack, which is encrypted for the module, so the
/// version cannot be read from it either. The main program keeps the one
/// it was built against as a 12-byte table, so it is found there by its
/// shape: four-byte aligned, a 2.0.0.0 firmware, a 2.2.0.x PHY and a 3.x
/// NWP (the SimpleLink CC31xx service-pack family; e.g. 1.08 to 1.12 want
/// PHY 2.2.0.6 / NWP 3.11.1.0, later releases 2.2.0.7 / 3.17.0.4). Only an
/// unambiguous match counts: none, or more than one, gives `None` and the
/// emulator keeps its default, as for an unknown release.
fn wlan_versions(main: &[u8]) -> Option<[u8; 12]> {
    let mut found = main
        .chunks_exact(4)
        .enumerate()
        .filter_map(|(i, _)| main.get(i * 4..i * 4 + 12))
        .filter(|r| r[..4] == [2, 0, 0, 0] && r[4..7] == [2, 2, 0] && r[8] == 3)
        .map(|r| <[u8; 12]>::try_from(r).unwrap());
    let first = found.next()?;
    found.next().is_none().then_some(first)
}

fn erased(len: usize) -> Vec<u8> {
    vec![0xFF; len]
}

fn put(flash: &mut [u8], at: usize, data: &[u8]) {
    flash[at..at + data.len()].copy_from_slice(data);
}

/// Decode `raw` (the `.dat`'s bytes) and lay out its images.
pub fn import(raw: &[u8]) -> Result<Release, String> {
    let c = container::open(raw)?;
    let model = c.model;
    // The autokey KEY, from the bootstrap's erased padding near the front
    // of the file. The 7300's update is not autokeyed at all.
    // (Early IC-7610 files key each domain separately: `decode` finds it.)
    let key = || {
        if c.feedback {
            return Ok(0);
        }
        sq6emm::derive_key(raw, 0x8000).ok_or_else(|| format!("cannot decode this {} update", model.label()))
    };
    let mut images = Images { flash: erased(model.flash_bytes()), fpga_flash: None, sub_program: None, sub_flash: None };
    let main = match model {
        // The container bytes after the header ARE the flash: bootstrap at
        // 0, slot A from 64 KiB, slot B and the slot marker left erased so
        // the boot loader takes slot A, as on a radio only ever updated
        // once (icom-emu's emu/flash_image.py, MIT, and its derivation).
        Model::Ic7300 => {
            let d = c.domains[0];
            let body = &raw[d.start..d.start + d.len];
            put(&mut images.flash, 0, body);
            program(body, BOOTSTRAP, false)?
        }
        // Bootstrap, slot A, and the same image again as slot B at 8 MiB;
        // the marker at 0xFF0000 stays erased, so slot A boots (SQ6EMM's
        // IC9700_FLASH_LAYOUT.md from real dumps; icom-emu's
        // machines/ic9700/tools/build_flash.py, MIT).
        Model::Ic9700 => {
            let body = decode(&c, 0, key()?, Anchor::BootstrapEnd)?;
            put(&mut images.flash, 0, &body);
            put(&mut images.flash, 0x80_0000, &body[BOOTSTRAP..]);
            program(&body, BOOTSTRAP, true)?
        }
        // Bootstrap and slot A as decoded (byte-identical to a real dump,
        // per SQ6EMM's IC705_FLASH_LAYOUT.md); slot B, the same image
        // 0x5F0000 higher; the marker at 0xBF0000 erased; the domain's
        // last 3.75 MiB (fonts, resources) at 0xC00000, where the firmware
        // reads them. Then the FPGA flash: the third domain, which starts
        // erased, expanded to the length the header gives for it.
        // (icom-emu's machines/ic705/tools/build_flash.py, MIT, has each
        // region's evidence.)
        Model::Ic705 => {
            let key = key()?;
            let body = decode(&c, 0, key, Anchor::BootstrapEnd)?;
            put(&mut images.flash, 0, &body[..0x60_0000]);
            put(&mut images.flash, 0x60_0000, &body[BOOTSTRAP..0x60_0000]);
            put(&mut images.flash, 0xC0_0000, &body[0x60_0000..]);
            let fpga = decode(&c, 2, key, Anchor::ErasedStart)?;
            let len = container::word(raw, 0x58)?;
            if len > 2 << 20 {
                return Err("the FPGA image is larger than its 2 MiB flash".into());
            }
            let (fpga, _) = sq6emm::lzss_decompress(&fpga, len)?;
            let mut flash = erased(2 << 20);
            put(&mut flash, 0, &fpga);
            images.fpga_flash = Some(flash);
            program(&body, BOOTSTRAP, true)?
        }
        // Main's 4 MiB domain is its flash's first 4 MiB (tools/fw_image.py
        // decode_7610; the private flash this app ran before matched it
        // byte for byte). The second domain is the display CPU's flash,
        // which carries its program packed at 64 KiB (notes/ic7610-images.md).
        // The third is the RF FPGA's serial flash (`rf_flash`).
        Model::Ic7610 => {
            let key = key()?;
            let body = decode(&c, 0, key, Anchor::BootstrapEnd)?;
            put(&mut images.flash, 0, &body);
            let sub = decode(&c, 1, key, Anchor::BootstrapEnd)?;
            images.sub_program = Some(program(&sub, BOOTSTRAP, true)?);
            let mut flash = erased(8 << 20);
            put(&mut flash, 0, &sub);
            images.sub_flash = Some(flash);
            // Not needed to boot (the header repeats the version Main asks
            // the FPGA for), so a release whose RF domain does not decode
            // still imports.
            images.fpga_flash = rf_flash(&c, key).ok();
            program(&body, BOOTSTRAP, false)?
        }
    };
    let region = match model {
        // "4.61-E00": the sixth character of the first unit field.
        Model::Ic705 => c.units[0].chars().nth(5).filter(|r| matches!(r, 'E' | 'J')),
        // "2.10-E00" for export builds; J builds leave the field empty.
        Model::Ic9700 => Some(c.units[1].chars().nth(5).unwrap_or('J')),
        Model::Ic7300 | Model::Ic7610 => None,
    };
    Ok(Release {
        model,
        md5: md5::hex(&md5::digest(raw)),
        version: version(&main),
        region,
        units: c.units.clone(),
        wlan_versions: if model == Model::Ic705 { wlan_versions(&main) } else { None },
        images,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::container as synthetic;

    /// A literal-only LZSS stream: a flag byte of all ones before every
    /// eight bytes. Valid Okumura input; no compression needed for a test.
    fn lzss_literals(data: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        for chunk in data.chunks(8) {
            out.push(0xFF);
            out.extend(chunk);
        }
        out
    }

    /// A synthetic "program": ARM vectors, then a version label and filler.
    fn arm_program(version: &str, len: usize) -> Vec<u8> {
        let mut p = ARM_VECTORS.repeat(4);
        p.extend(b"\0Ver\0");
        p.extend(version.as_bytes());
        p.push(0);
        p.resize(len, 0x5A);
        p
    }

    /// A decoded main domain: bootstrap (vectors, then erased), then the
    /// program at 64 KiB in the given header shape, then erased to `len`.
    fn main_domain(len: usize, packed: bool, program: &[u8]) -> Vec<u8> {
        let mut d = erased(len);
        put(&mut d, 0, &ARM_VECTORS);
        let stream = lzss_literals(program);
        let mut at = BOOTSTRAP;
        if packed {
            put(&mut d, at, &(stream.len() as u32).to_le_bytes());
            at += 4;
        }
        put(&mut d, at, &(program.len() as u32).to_le_bytes());
        put(&mut d, at + 4, &stream);
        d
    }

    /// Encode `plain` as a domain of a file whose header is `header` long,
    /// with this test's KEY and an arbitrary first feedback byte.
    fn encode(plain: &[u8], header: usize, key: u8) -> Vec<u8> {
        sq6emm::autokey_encode(plain, header, key, 0x3C)
    }

    #[test]
    fn an_ic7300_update_is_its_flash_after_the_header() {
        let main = main_domain(0x2_0000, false, &arm_program("1.43", 0x800));
        let raw = synthetic(Model::Ic7300, &["3.11", "2.00", "3.16"], &[main.clone(), vec![1; 9]]);
        let r = import(&raw).unwrap();
        assert_eq!(r.model, Model::Ic7300);
        assert_eq!(r.images.flash.len(), 8 << 20);
        assert_eq!(r.images.flash[..main.len()], main[..]);
        assert!(r.images.flash[main.len()..].iter().all(|&b| b == 0xFF));
        assert_eq!(r.version.as_deref(), Some("1.43"));
        assert_eq!(r.units, ["3.11", "2.00", "3.16"]);
        assert_eq!(r.region, None);
        assert_eq!(r.md5, md5::hex(&md5::digest(&raw)));
    }

    #[test]
    fn an_ic9700_update_fills_both_slots_and_leaves_the_marker_erased() {
        let key = 0x6D;
        let main = main_domain(0x80_0000, true, &arm_program("1.50", 0x1000));
        let raw = synthetic(Model::Ic9700, &["2.00-000", "2.10-E00", "3.62", "3.27"], &[encode(&main, 0x38, key)]);
        let r = import(&raw).unwrap();
        let f = &r.images.flash;
        assert_eq!(f[..0x80_0000], main[..]);
        assert_eq!(f[0x80_0000..0xFF_0000], main[BOOTSTRAP..]);
        assert!(f[0xFF_0000..].iter().all(|&b| b == 0xFF));
        assert_eq!((r.version.as_deref(), r.region), (Some("1.50"), Some('E')));
        assert_eq!(r.units[2..], ["3.62", "3.27"]);
        // A Japanese build leaves the region field empty.
        let raw = synthetic(Model::Ic9700, &["2.00-000", "", "3.62", "3.27"], &[encode(&main, 0x38, key)]);
        assert_eq!(import(&raw).unwrap().region, Some('J'));
    }

    #[test]
    fn an_ic705_update_maps_three_regions_and_expands_its_fpga_flash() {
        let key = 0x19;
        let mut main = main_domain(0x9C_0000, true, &arm_program("1.41", 0x1000));
        put(&mut main, 0x60_0000, b"resources");
        // The FPGA domain starts erased and expands to the header's length.
        let mut fpga = vec![0xFF; 16];
        fpga.extend(b"bitstream");
        let stream = lzss_literals(&fpga);
        let mut raw = synthetic(
            Model::Ic705,
            &["4.61-E00", "1.00-000", "1.20-E00", "1.41", "3.06", "3.00", "3.00"],
            &[encode(&main, 0x64, key), vec![], encode(&stream, 0x64, key)],
        );
        raw[0x58..0x5C].copy_from_slice(&(fpga.len() as u32).to_le_bytes());
        let r = import(&raw).unwrap();
        let f = &r.images.flash;
        assert_eq!(f[..0x60_0000], main[..0x60_0000]);
        assert_eq!(f[0x60_0000..0xBF_0000], main[BOOTSTRAP..0x60_0000]);
        assert!(f[0xBF_0000..0xC0_0000].iter().all(|&b| b == 0xFF), "slot marker erased");
        assert_eq!(&f[0xC0_0000..0xC0_0009], b"resources");
        let fpga_flash = r.images.fpga_flash.unwrap();
        assert_eq!((fpga_flash.len(), &fpga_flash[..fpga.len()]), (2 << 20, &fpga[..]));
        assert_eq!((r.version.as_deref(), r.region), (Some("1.41"), Some('E')));
    }

    /// The WLAN table is found by its shape, aligned and unambiguous; the
    /// same bytes off alignment, or a second candidate, find nothing.
    #[test]
    fn an_ic705_main_program_names_the_wlan_versions_it_wants() {
        let table = [2, 0, 0, 0, 2, 2, 0, 9, 3, 40, 5, 6];
        let mut main = arm_program("1.41", 0x1000);
        put(&mut main, 0x800, &table);
        assert_eq!(wlan_versions(&main), Some(table));
        let mut twice = main.clone();
        put(&mut twice, 0x900, &[2, 0, 0, 0, 2, 2, 0, 8, 3, 1, 1, 1]);
        assert_eq!(wlan_versions(&twice), None);
        let mut skewed = arm_program("1.41", 0x1000);
        put(&mut skewed, 0x802, &table);
        assert_eq!(wlan_versions(&skewed), None);
        assert_eq!(wlan_versions(&arm_program("1.41", 0x1000)), None);
    }

    #[test]
    fn an_ic7610_update_gives_main_flash_and_the_display_cpus_program_and_flash() {
        let key = 0xF4;
        let main = main_domain(0x40_0000, false, &arm_program("1.45", 0x1000));
        let sub_program = arm_program("9.99", 0x2000);
        let sub = main_domain(0x40_0000, true, &sub_program);
        let raw = synthetic(
            Model::Ic7610,
            &["3.01-000", "3.91-000", "2.00", "3.38"],
            &[encode(&main, 0x34, key), encode(&sub, 0x34, key), vec![9; 32]],
        );
        let r = import(&raw).unwrap();
        assert_eq!(r.images.flash.len(), 8 << 20);
        assert_eq!(r.images.flash[..0x40_0000], main[..]);
        assert_eq!(r.images.sub_program.unwrap(), sub_program);
        let sub_flash = r.images.sub_flash.unwrap();
        assert_eq!((sub_flash.len(), &sub_flash[..0x40_0000]), (8 << 20, &sub[..]));
        assert_eq!((r.version.as_deref(), r.region), (Some("1.45"), None));
    }

    #[test]
    fn an_early_ic7610_update_decodes_each_domain_with_its_own_key() {
        let main = main_domain(0x40_0000, false, &arm_program("1.03", 0x1000));
        let sub_program = arm_program("9.99", 0x2000);
        let sub = main_domain(0x40_0000, true, &sub_program);
        let mut raw = synthetic(
            Model::Ic7610,
            &["2.00-000", "3.31-000", "2.00", "3.07"],
            &[feedback::encode(&main, 0x34, 0xB0), feedback::encode(&sub, 0x34, 0xB2), vec![9; 32]],
        );
        raw[3] = 0x44;
        // The seals were made over these bytes; only the magic changed.
        let r = import(&raw).unwrap();
        assert_eq!(r.images.flash[..0x40_0000], main[..]);
        assert_eq!(r.images.sub_program.unwrap(), sub_program);
        assert_eq!(r.version.as_deref(), Some("1.03"));
        // Decoded as an autokey file instead, it would not be a bootstrap.
        raw[3] = 0x45;
        assert!(import(&raw).is_err());
    }

    /// An RF serial flash as the update packs it: the version record (whose
    /// eight characters make the first flag byte 0xFF), erased space, data.
    fn rf_stream(version: &[u8; 3]) -> (Vec<u8>, Vec<u8>) {
        let mut image = version.to_vec();
        image.extend(b"01120");
        image.resize(0x3000, 0xFF);
        image.extend((0..0x800u32).map(|i| (i * 13 % 251) as u8));
        let stream = lzss_literals(&image);
        assert_eq!(stream[0], 0xFF);
        (image, stream)
    }

    /// The header word after the RF domain's length is its expanded length.
    fn with_expanded(mut raw: Vec<u8>, len: usize) -> Vec<u8> {
        raw[0x30..0x34].copy_from_slice(&(len as u32).to_le_bytes());
        raw
    }

    #[test]
    fn an_ic7610_update_expands_its_rf_fpga_flash() {
        let key = 0xF4;
        let main = main_domain(0x40_0000, false, &arm_program("1.45", 0x1000));
        let sub = main_domain(0x40_0000, true, &arm_program("9.99", 0x2000));
        let (image, stream) = rf_stream(b"338");
        let raw = synthetic(
            Model::Ic7610,
            &["3.01-000", "3.91-000", "2.00", "3.38"],
            &[encode(&main, 0x34, key), encode(&sub, 0x34, key), sq6emm::autokey_encode(&stream, 0x34, key, 0x77)],
        );
        let r = import(&with_expanded(raw.clone(), image.len())).unwrap();
        let flash = r.images.fpga_flash.unwrap();
        assert_eq!(flash.len(), RF_FLASH);
        assert_eq!(flash[..image.len()], image[..]);
        assert!(flash[image.len()..].iter().all(|&b| b == 0xFF));
        // A length the stream does not end at is not a decode, and the
        // release still imports without its RF flash.
        let r = import(&with_expanded(raw, image.len() - 1)).unwrap();
        assert!(r.images.fpga_flash.is_none());
        assert!(r.images.sub_program.is_some());
    }

    #[test]
    fn an_early_ic7610_updates_rf_flash_is_found_by_the_one_key_that_ends_its_stream() {
        let main = main_domain(0x40_0000, false, &arm_program("1.03", 0x1000));
        let sub = main_domain(0x40_0000, true, &arm_program("9.99", 0x2000));
        let (image, stream) = rf_stream(b"307");
        // Not the other domains' KEYs: each domain has its own.
        for rf_key in [0x6C, 0x00, 0xB0] {
            let mut raw = synthetic(
                Model::Ic7610,
                &["2.00-000", "3.31-000", "2.00", "3.07"],
                &[feedback::encode(&main, 0x34, 0xB0), feedback::encode(&sub, 0x34, 0xB2),
                  feedback::encode(&stream, 0x34, rf_key)],
            );
            raw[3] = 0x44;
            let r = import(&with_expanded(raw, image.len())).unwrap();
            assert_eq!(r.images.fpga_flash.unwrap()[..image.len()], image[..], "KEY {rf_key:#x}");
        }
    }

    #[test]
    fn a_wrong_key_or_a_scrambled_bootstrap_is_refused() {
        let main = main_domain(0x80_0000, true, &arm_program("1.50", 0x1000));
        let mut stored = encode(&main, 0x38, 0x2B);
        // Lose the erased run the KEY is read from: nothing to decode with.
        stored[..0x8000].iter_mut().for_each(|b| *b = 0);
        let raw = synthetic(Model::Ic9700, &[], &[stored]);
        assert!(import(&raw).unwrap_err().contains("cannot decode"));
    }

    #[test]
    fn the_version_falls_back_to_the_one_repeated_version_string() {
        let mut p = b"\x001.20\0\x001.20\0\x003.06\0\x001.20\0".to_vec();
        p.extend(b"no label");
        assert_eq!(version(&p).as_deref(), Some("1.20"));
        assert_eq!(version(b"\x001.20\0 once"), None);
    }
}
