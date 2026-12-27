//! Radio-neutral FWMOD engine. Recipe format and algorithms adapted from
//! icom-emu, Copyright (c) 2026 Jarkko Vääräniemi, MIT (LICENSES/icom-emu-MIT.txt).
pub mod build;
pub mod codec;
pub mod data;
pub mod radios;
pub use radios::ic7300::generators;
pub mod json;
pub mod lzss;
mod md5;
pub mod recipe;
pub mod storage;
pub use build::{Artifact, Build};
pub use data::{Catalogue, Profile};
pub use md5::{digest, md5};
pub use recipe::Recipe;

/// Stable §16 refusal vocabulary. Details are diagnostic; branch on the code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(non_camel_case_types)]
pub enum Code {
    E_RECIPE,
    E_HEX,
    E_EXPECT_TOO_LONG,
    E_REPLACE_LENGTH,
    E_EXPECT_MISMATCH,
    E_MD5_MISMATCH,
    E_PADDING_NOT_ZERO,
    E_OVERLAP,
    E_BOUNDS,
    E_BUDGET,
    E_WRONG_RADIO,
    E_WRONG_RELEASE,
    E_UNKNOWN_FIRMWARE,
    E_CODEC,
    E_NO_TABLE,
    E_ASSET_NOT_IN_CONTAINER,
    E_TABLE,
    E_RESTRICTED,
    E_GROUP,
    E_PARAMETER,
    E_OUTPUT_PATH,
    E_INTERNAL,
}
impl Code {
    pub fn ui_message(self) -> &'static str {
        match self {
            Self::E_RECIPE => "The recipe is malformed or uses an unsupported field.",
            Self::E_HEX => "Use lowercase hexadecimal text in this field.",
            Self::E_EXPECT_TOO_LONG => "The recipe quotes too many original bytes; use a digest.",
            Self::E_REPLACE_LENGTH => {
                "Replacement bytes must have the same length as expected bytes."
            }
            Self::E_EXPECT_MISMATCH => {
                "The bytes do not match the recipe; choose the correct stock firmware."
            }
            Self::E_MD5_MISMATCH => {
                "The data digest does not match; choose an undamaged stock file."
            }
            Self::E_PADDING_NOT_ZERO => "The declared free space contains data.",
            Self::E_OVERLAP => "Two operations write the same bytes; choose compatible recipes.",
            Self::E_BOUNDS => "The write is outside the declared writable region.",
            Self::E_BUDGET => {
                "The build exceeds a storage or memory budget; use a smaller modification."
            }
            Self::E_WRONG_RADIO => "The recipe or table is for another radio.",
            Self::E_WRONG_RELEASE => "The recipe or table is for another firmware release.",
            Self::E_UNKNOWN_FIRMWARE => "No stock release table matches this file.",
            Self::E_CODEC => "The container format is invalid or has no registered codec.",
            Self::E_NO_TABLE => "This firmware has no proven table for the feature.",
            Self::E_ASSET_NOT_IN_CONTAINER => {
                "This asset lives on factory flash and is not written by updates."
            }
            Self::E_TABLE => {
                "The release table is malformed or its evidence does not match the file."
            }
            Self::E_RESTRICTED => "This recipe needs the operator restriction gate.",
            Self::E_GROUP => "Choose only one recipe from this group.",
            Self::E_PARAMETER => "A feature parameter is invalid or unsupported.",
            Self::E_OUTPUT_PATH => {
                "Firmware output must stay in private storage or outside the repository."
            }
            Self::E_INTERNAL => "The encoded output failed verification; no output may be used.",
        }
    }
}
#[derive(Debug, Clone)]
pub struct Error {
    pub code: Code,
    pub reason: String,
}
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} [{:?}] {}",
            self.code.ui_message(),
            self.code,
            self.reason
        )
    }
}
impl std::error::Error for Error {}
pub type Result<T> = std::result::Result<T, Error>;
pub fn err(code: Code, reason: impl Into<String>) -> Error {
    Error {
        code,
        reason: reason.into(),
    }
}
pub(crate) fn require(ok: bool, code: Code, reason: impl Into<String>) -> Result<()> {
    if ok { Ok(()) } else { Err(err(code, reason)) }
}
pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}
pub fn h(v: usize) -> String {
    format!("{v:#x}")
}
