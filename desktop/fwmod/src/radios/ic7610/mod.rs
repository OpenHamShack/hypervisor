//! IC-7610 read-only codec for the public MIT release.
//!
//! Clean-room contract (release-blocking): this module carries NO IC-7610
//! firmware bytes, digests, build tags, version strings or per-build addresses.
//! Every release-specific value — identity, stock MD5, regions, assets,
//! evidence — comes from the user-supplied Profile table, exactly as the
//! IC-7300 codec does. The only numeric constants here are the post-extraction
//! FLASH-slot framing, and each is deliberately limited to what the in-repo
//! `radios/ic7610` emulator crate already states, because that crate is the
//! only sanctioned authority for the IC-7610 image format in this codebase:
//!   - the main program slot begins at BOOT (`radios/ic7610` board.rs/receive.rs
//!     both use 0x10000 as the slot/bootstrap boundary);
//!   - a single little-endian u32 giving the decompressed length precedes its
//!     Okumura LZSS stream (`radios::ic7610::IMAGE_LEN_AT` and its comment);
//!   - the decompressed program loads at 0x2000_5000
//!     (`radios::ic7610::MAIN_ENTRY`).
//! The length bound is the SoC flash size (`radios::ic7610::SOC.flash_size`),
//! used only to reject an implausible length word, not as a firmware fact. The
//! shared `crate::lzss` is the format-neutral Okumura decoder.
//!
//! Why building is DISABLED, not a full table-driven round trip like IC-7300:
//! two independent reasons, either sufficient on its own.
//!   1. Clean room. Patching the shipped update needs the IC-7610 updater .dat
//!      ENVELOPE — its multi-domain table, per-domain MD5 seals and domain-1
//!      autokey. That envelope is characterised only in private host tooling,
//!      never in the emulator crate, and `decode`/`probe` here receive no
//!      Profile, so it can be neither embedded (it would leak reverse-
//!      engineering data into a public repo) nor driven from the table.
//!   2. Safety. Even privately, a safe re-encode is unproven: the updater's
//!      bank-selection and slot-marker semantics have had no hardware pass, and
//!      the display/FPGA domains remain opaque.
//! So this codec identifies and decodes the EXTRACTED flash image read-only,
//! like the IC-9700 codec, and offers no modifications. Lifting it to a full
//! codec needs the .dat envelope expressed in the emulator crate (or a table
//! route into `decode`) AND a hardware-verified safe re-encode.
mod validation;
use crate::{
    Build, Code, Profile, Recipe, Result,
    codec::{BuildMode, ContainerCodec, Image, SealDomain, word},
    err,
    json::Value,
    lzss, md5, obj, require,
};
use std::collections::BTreeMap;

/// Slot/bootstrap boundary; `radios/ic7610` board.rs and receive.rs both use it.
const BOOT: usize = 0x10000;
/// Decompressed main program load address; `radios::ic7610::MAIN_ENTRY`.
const LOAD_ADDRESS: usize = 0x2000_5000;
/// SoC flash size (`radios::ic7610::SOC.flash_size`); a sanity bound on the
/// decompressed length word, not a claim about any build.
const FLASH_SIZE: usize = 16 << 20;
pub const BUILD_DISABLED: &str = "IC-7610 building is not supported: the updater .dat re-encode and its \
     bank/slot-marker semantics are unproven, and the container envelope is not \
     expressed in the clean-room emulator crate";

pub struct IC7610;

/// Extract the main program from the slot using only emulator-crate framing:
/// a little-endian length word at BOOT, then the Okumura LZSS stream. Returns
/// the declared length and the decompressed bytes. Pure structure, no firmware
/// constants and no envelope seals (the extracted flash carries none).
fn slot_main(stock: &[u8]) -> Result<(usize, Vec<u8>)> {
    require(
        stock.len() > BOOT + 4,
        Code::E_CODEC,
        "truncated IC-7610 flash image",
    )?;
    let size = word(stock, BOOT)?;
    require(
        (0x40..=FLASH_SIZE).contains(&size),
        Code::E_CODEC,
        "implausible decompressed length",
    )?;
    let (main, _) = lzss::decompress(&stock[BOOT + 4..], size)?;
    require(
        main.len() == size,
        Code::E_CODEC,
        "LZSS stream shorter than its declared length",
    )?;
    require(
        main[..4] != [0; 4] && main[..4] != [0xff; 4],
        Code::E_CODEC,
        "no program at the slot entry",
    )?;
    Ok((size, main))
}

/// Scan the decoded program for the conventional Icom "<model> Ver\0X.YZ"
/// literal, mirroring the IC-7300 codec. The literal is the radio's own model
/// name, not a reverse-engineered build fingerprint. (The exact IC-7610 literal
/// is unconfirmed here because no firmware input is present; this follows the
/// IC-7300 convention and a mismatch simply refuses the table.)
fn scan_version(main: &[u8]) -> Result<String> {
    let prefix = b"IC-7610 Ver\0";
    for (i, w) in main.windows(prefix.len()).enumerate() {
        if w != prefix {
            continue;
        }
        let tail = &main[i + prefix.len()..];
        let a = tail.iter().take_while(|b| b.is_ascii_digit()).count();
        if a > 0 && tail.get(a) == Some(&b'.') {
            let b = tail[a + 1..]
                .iter()
                .take_while(|b| b.is_ascii_digit())
                .count();
            if b > 0 {
                return Ok(std::str::from_utf8(&tail[..a + 1 + b]).unwrap().into());
            }
        }
    }
    Err(err(Code::E_CODEC, "no IC-7610 version literal in program"))
}

impl ContainerCodec for IC7610 {
    fn name(&self) -> &str {
        "ic7610-rza1-v1"
    }
    fn model(&self) -> &str {
        "IC-7610"
    }
    fn build_mode(&self) -> BuildMode {
        BuildMode::Disabled(BUILD_DISABLED)
    }
    fn probe(&self, stock: &[u8]) -> bool {
        slot_main(stock).is_ok()
    }
    fn decode(&self, stock: &[u8]) -> Result<Image> {
        let (size, main) = slot_main(stock)?;
        // No writable spaces: the extracted flash has no sealed update envelope
        // and no modification table is proved. One read-only domain spans it,
        // authenticated externally by the identity MD5 (as for the IC-9700).
        Ok(Image {
            spaces: BTreeMap::new(),
            domains: vec![SealDomain {
                name: "main".into(),
                start: 0,
                end: stock.len(),
                digest_offset: 0,
                algorithm: "external-md5".into(),
                editable: false,
            }],
            metadata: obj! {
                "model": self.model(),
                "container_md5": md5(stock),
                "load_address": LOAD_ADDRESS,
                "slot_start": BOOT,
                "main_length": size,
                "main_md5": md5(&main),
                "preserved_components": "read-only: the display/FPGA domains and the update envelope are opaque; no proven IC-7610 modification table",
                "build_disabled": BUILD_DISABLED
            },
        })
    }
    fn release(&self, stock: &[u8], _image: &Image) -> Result<String> {
        let (_, main) = slot_main(stock)?;
        scan_version(&main)
    }
    fn validate_table(&self, p: &Profile, image: Option<&Image>) -> Result<()> {
        validation::validate(p, image)
    }
    fn generate(&self, b: &Build, feature: &str, _: &Value) -> Result<Recipe> {
        Err(err(
            Code::E_NO_TABLE,
            format!(
                "{}; {BUILD_DISABLED}",
                b.profile.unavailable[feature]
                    .as_str()
                    .unwrap_or("no proven IC-7610 feature table")
            ),
        ))
    }
    fn encode(&self, _: &[u8], _: &Image) -> Result<Vec<u8>> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn verify(&self, _: &[u8], _: &[u8], _: &Image) -> Result<()> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn budget(&self, _: &[u8], _: &[u8], _: &Image) -> Result<Value> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn summary(&self, _: &[u8], image: &Image) -> Result<Value> {
        Ok(Value::Object(
            ["load_address", "slot_start", "main_length", "main_md5"]
                .iter()
                .map(|k| (k.to_string(), image.metadata[*k].clone()))
                .collect(),
        ))
    }
}
