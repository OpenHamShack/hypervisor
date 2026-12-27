//! Upload transaction, shared by the board and firmware-free TCP tests.
use alloc::string::String;
use crate::{card_io, radios};

/// The complete put allowlist. Removal retains radios::parse_path's allowlist.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target<'a> {
    Image(&'a str),
    Dialogs,
    Config,
}
impl<'a> Target<'a> {
    pub fn parse(path: &'a str) -> radios::Result<Self> {
        match path {
            "debug/dialogs.txt" => Ok(Self::Dialogs),
            "debug/config.txt" => Ok(Self::Config),
            _ => match radios::parse_path(path) {
                Ok(radios::File::Image(name)) => Ok(Self::Image(name)),
                _ => Err("put accepts radios/NAME.img, debug/dialogs.txt or debug/config.txt"),
            },
        }
    }
    pub fn path(self) -> String {
        match self {
            Self::Image(name) => radios::image_path(name),
            Self::Dialogs => String::from("debug/dialogs.txt"),
            Self::Config => String::from("debug/config.txt"),
        }
    }
    pub fn check_size(self, len: usize) -> radios::Result<()> {
        match self {
            Self::Image(name) if !radios::valid_name(name) || len == 0 || len > radios::IMAGE_MAX =>
                Err("invalid radio image size or name"),
            Self::Dialogs | Self::Config if len > crate::debug_config::FILE_MAX =>
                Err("debug file exceeds 16384 bytes"),
            _ => Ok(()),
        }
    }
    /// Debug files are next-start configuration; only the idle picker writes
    /// them. In particular, never mutate the immutable running dialog table.
    pub fn check(self, len: usize, radio: &[u8]) -> radios::Result<()> {
        self.check_size(len)?;
        if !matches!(self, Self::Image(_)) && radio != b"picker" {
            return Err("return to the picker before putting debug files");
        }
        Ok(())
    }
    fn validate(self, bytes: &[u8]) -> radios::Result<()> {
        match self {
            Self::Image(_) => cardstore::image::validate_with(
                bytes, cardstore::image::FLASH, card_io::service).map(|_| ()),
            Self::Dialogs => hv_core::errwatch::Table::parse(bytes).map(|_| ()),
            Self::Config => crate::debug_config::config_validate(bytes),
        }
    }
    fn stream<D: fatfs::BlockDevice>(self, dev: D, len: usize,
        mut source: impl FnMut(usize, &mut [u8]) -> fatfs::Result<()>) -> radios::Result<()> {
        if let Self::Image(name) = self { return radios::put_stream(dev, name, len, source); }
        let io = fatfs::Error::describe;
        let mut fs = match fatfs::Volume::open_data(dev).map_err(io)? {
            fatfs::Volume::Fat(fs) => fs,
            _ => return Err("debug card is not FAT"),
        };
        fs.preserve_boot_state();
        match fs.stat("debug") {
            Ok(e) if e.dir => {},
            Ok(_) => return Err("debug directory is a file"),
            Err(fatfs::Error::NotFound) => fs.mkdir("debug").map_err(io)?,
            Err(e) => return Err(e.describe()),
        }
        // Empty files validly clear configuration. FAT's streaming API needs
        // at least one cluster; use its verified empty-file replacement here.
        if len == 0 {
            source(0, &mut []).map_err(io)?;
            fs.write_verified(&self.path(), &[]).map_err(io)
        } else {
            fs.write_stream_verified(&self.path(), len, source).map_err(io)
        }
    }
}
/// Static staging is retained only to validate the complete packed image.
/// FAT receives/reads back each 64 KiB before the following chunk arrives.
/// All written staging bytes are cleared on every exit. No image allocation.
pub fn put<D: fatfs::BlockDevice>(
    dev: D,
    name: &str,
    len: usize,
    crc: u32,
    staging: &mut [u8],
    micros: impl FnMut() -> u64,
) -> (usize, radios::Result<()>) {
    put_target(dev, Target::Image(name), len, crc, staging, micros)
}

pub fn put_target<D: fatfs::BlockDevice>(
    dev: D, target: Target<'_>, len: usize, crc: u32, staging: &mut [u8],
    mut micros: impl FnMut() -> u64,
) -> (usize, radios::Result<()>) {
    if let Err(e) = target.check_size(len) { return (0, Err(e)); }
    if staging.len() != len {
        return (0, Err("upload buffer length"));
    }
    let mut received = 0;
    let mut sum = 0;
    let mut last = micros();
    let mut why = None;
    let result = target.stream(dev, len, |off, bytes| {
        let result = (|| {
            if bytes.is_empty() {
                card_io::receive(&mut [])?;
                if sum != crc {
                    return Err("upload CRC mismatch");
                }
                target.validate(staging)?;
                // A disconnect or access change during validation also cancels
                // publication, while a normal peer half-close is permitted.
                card_io::receive(&mut [])?;
                return Ok(());
            }
            let mut done = 0;
            while done < bytes.len() {
                let n = card_io::receive(&mut bytes[done..])?;
                if n == 0 {
                    if micros().saturating_sub(last) >= 30_000_000 {
                        return Err("upload idle timeout");
                    }
                    continue;
                }
                staging[off + done..off + done + n].copy_from_slice(&bytes[done..done + n]);
                sum = hv_core::crc32::update(sum, &bytes[done..done + n]);
                done += n;
                received += n;
                last = micros();
            }
            Ok(())
        })();
        result.map_err(|e| {
            why = Some(e);
            fatfs::Error::Invalid
        })
    });
    staging[..received].fill(0);
    (received, result.map_err(|e| why.unwrap_or(e)))
}
