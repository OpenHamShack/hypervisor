//! Command-line options. The window is the product and needs none of
//! these; they exist so a machine nobody is sitting at can still prove the
//! app boots a radio. That came up on a Mac driven over ssh: macOS will
//! neither let a process click another app's button nor capture its window
//! without a permission only granted at the screen, so "launch it and take
//! a screenshot" could not show more than the desktop wallpaper. The app
//! writing its own LCD needs no permission on any platform, and a user can
//! attach the same picture to a bug report.
use std::ffi::OsString;
use std::io;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Options {
    /// Start the saved radio and firmware at once instead of waiting for
    /// the Start button.
    pub start: bool,
    /// Write the LCD here as a PNG, then close the window.
    pub lcd_snapshot: Option<PathBuf>,
    /// Guest seconds to run before the snapshot. Guest rather than wall
    /// time, so the picture shows the same boot stage on a slow host as on
    /// a fast one. 45 s by default: at 15 the 705 on the Fastest clock
    /// still shows a black LCD; by 45 it is on its main screen.
    pub after_s: f64,
}

pub const USAGE: &str = "usage: ohs-emulator [--start] [--lcd-snapshot FILE.png [--after GUEST_SECONDS]]";

impl Options {
    pub fn parse(args: impl IntoIterator<Item = OsString>) -> Result<Options, String> {
        let mut o = Options { after_s: 45.0, ..Options::default() };
        let mut args = args.into_iter();
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--start") => o.start = true,
                Some("--lcd-snapshot") => {
                    o.lcd_snapshot = Some(args.next().ok_or("--lcd-snapshot needs a file")?.into());
                }
                Some("--after") => {
                    let v = args.next().ok_or("--after needs a number of seconds")?;
                    o.after_s = v
                        .to_str()
                        .and_then(|s| s.parse().ok())
                        .filter(|s: &f64| s.is_finite() && *s >= 0.0)
                        .ok_or_else(|| format!("--after: not a number of seconds: {v:?}"))?;
                }
                // macOS passes -psn_... to an app opened from Finder on
                // older systems; it is not ours to reject.
                Some(s) if s.starts_with("-psn_") => {}
                _ => return Err(format!("unknown argument {arg:?}\n{USAGE}")),
            }
        }
        // A snapshot of a radio that never starts would wait forever.
        if o.lcd_snapshot.is_some() {
            o.start = true;
        }
        Ok(o)
    }
}

/// Write RGBA8 pixels as a PNG.
pub fn write_png(path: &Path, width: usize, height: usize, rgba: &[u8]) -> io::Result<()> {
    if rgba.len() != width * height * 4 {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "pixel buffer does not match the LCD size"));
    }
    let file = io::BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = png::Encoder::new(file, width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(io::Error::other)?;
    writer.write_image_data(rgba).map_err(io::Error::other)?;
    writer.finish().map_err(io::Error::other)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Result<Options, String> {
        Options::parse(args.iter().map(OsString::from))
    }

    #[test]
    fn no_arguments_waits_for_the_start_button() {
        assert_eq!(parse(&[]).unwrap(), Options { after_s: 45.0, ..Options::default() });
    }

    #[test]
    fn a_snapshot_implies_start() {
        let o = parse(&["--lcd-snapshot", "x.png", "--after", "7.5"]).unwrap();
        assert!(o.start);
        assert_eq!(o.lcd_snapshot, Some(PathBuf::from("x.png")));
        assert_eq!(o.after_s, 7.5);
    }

    #[test]
    fn bad_arguments_are_refused() {
        assert!(parse(&["--after", "soon"]).is_err());
        assert!(parse(&["--after", "-1"]).is_err());
        assert!(parse(&["--lcd-snapshot"]).is_err());
        assert!(parse(&["--fast"]).is_err());
    }

    #[test]
    fn the_png_decodes_to_the_same_pixels() {
        let dir = std::env::temp_dir().join(format!("ohs-emulator-cli-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("lcd.png");
        let rgba: Vec<u8> = (0..3 * 2 * 4).map(|i| (i * 11) as u8).collect();
        write_png(&path, 3, 2, &rgba).unwrap();
        let decoder = png::Decoder::new(io::BufReader::new(std::fs::File::open(&path).unwrap()));
        let mut reader = decoder.read_info().unwrap();
        let mut out = vec![0; reader.output_buffer_size().unwrap()];
        let info = reader.next_frame(&mut out).unwrap();
        assert_eq!((info.width, info.height), (3, 2));
        assert_eq!(&out[..info.buffer_size()], &rgba[..]);
        assert!(write_png(&path, 4, 2, &rgba).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
