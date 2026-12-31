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
    /// Front-panel keys to press, by name, each at a guest time and held
    /// for a guest time. A fresh radio waiting in standby needs none: the
    /// app holds POWER for it (worker::SwitchOn) unless the script presses
    /// POWER itself, which turns that off for the run (App::start).
    pub presses: Vec<Press>,
    /// Touches on the LCD, by screen pixel, each at a guest time and held
    /// for a guest time: what a key script cannot reach on a radio whose
    /// menus are touch-only (the IC-7610's SET > Others > Reset, which is
    /// how its factory defaults were compared with a blank EEPROM's).
    pub taps: Vec<Tap>,
    /// Write the whole window as a PNG (the radio's body and all, as
    /// drawn), then close: the picture a person would see, which the LCD
    /// snapshot alone cannot show.
    pub window_snapshot: Option<PathBuf>,
    /// This run's view, over the saved one (not saved).
    pub view: Option<crate::settings::View>,
    /// This run's model file, over the saved one (not saved).
    pub model: Option<PathBuf>,
    /// Draw the radio's body on the CPU even with OpenGL there: the
    /// Direct3D fallback's path, provable on any machine.
    pub software_panel: bool,
    /// Windows: start on the Direct3D 12 fallback rather than OpenGL, as a
    /// machine without OpenGL 2 does (src/main.rs) - to prove that path on
    /// a machine that has OpenGL, or to step round a broken driver.
    /// Ignored elsewhere, where there is no Direct3D.
    pub direct3d: bool,
}

pub const USAGE: &str = "usage: ohs-emulator [--start] [--lcd-snapshot FILE.png | --window-snapshot FILE.png] \
     [--after GUEST_SECONDS] [--press KEY@GUEST_SECONDS[+HOLD_SECONDS]]... [--tap X,Y@GUEST_SECONDS[+HOLD_SECONDS]]... \
     [--view radio|screen] \
     [--model FILE.ihvm] [--software-panel] [--direct3d]";

#[derive(Clone, Debug, PartialEq)]
pub struct Press {
    pub key: String,
    pub at_s: f64,
    /// Icom's POWER wants about a second held before it acts (hv's release
    /// matrix presses it for 1000 ms), so that is the default.
    pub hold_s: f64,
}

impl Press {
    fn parse(v: &str) -> Option<Press> {
        let seconds = |t: &str| t.parse().ok().filter(|t: &f64| t.is_finite() && *t >= 0.0);
        let (key, when) = v.split_once('@')?;
        let (at, hold) = when.split_once('+').unwrap_or((when, "1"));
        (!key.is_empty()).then_some(Press { key: key.into(), at_s: seconds(at)?, hold_s: seconds(hold)? })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Tap {
    /// LCD pixel, as the screenshots number them.
    pub at: (i32, i32),
    pub at_s: f64,
    /// 150 ms by default: the window's own click (panel::input_for's
    /// `tap`), long enough for every radio's touch scan to see it.
    pub hold_s: f64,
}

impl Tap {
    fn parse(v: &str) -> Option<Tap> {
        let seconds = |t: &str| t.parse().ok().filter(|t: &f64| t.is_finite() && *t >= 0.0);
        let (xy, when) = v.split_once('@')?;
        let (x, y) = xy.split_once(',')?;
        let (at, hold) = when.split_once('+').unwrap_or((when, "0.15"));
        let pixel = |p: &str| p.trim().parse::<i32>().ok().filter(|p| *p >= 0);
        Some(Tap { at: (pixel(x)?, pixel(y)?), at_s: seconds(at)?, hold_s: seconds(hold)? })
    }
}

/// Keys a script may never press: anything that transmits or starts a
/// tuner cycle (which transmits). Matched on the radio's own key names, and
/// the table's `transmit` key besides, so a renamed key is still caught.
const NEVER_PRESSED: [&str; 4] = ["TRANSMIT", "PTT", "TUNE", "TX"];

/// The key id for `--press`'s `name` in `tables`, or why not.
pub fn press_key(tables: &parts::fpctl::Tables, name: &str) -> Result<usize, String> {
    let id = tables
        .keys
        .iter()
        .position(|k| k.eq_ignore_ascii_case(name))
        .ok_or_else(|| format!("--press: {} has no key {name:?}", tables.radio))?;
    let upper = name.to_ascii_uppercase();
    if tables.transmit == Some(id as u8) || NEVER_PRESSED.iter().any(|w| upper.contains(w)) {
        return Err(format!("--press: {name} transmits; a script never presses it"));
    }
    Ok(id)
}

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
                Some("--window-snapshot") => {
                    o.window_snapshot = Some(args.next().ok_or("--window-snapshot needs a file")?.into());
                }
                Some("--view") => {
                    let v = args.next().ok_or("--view needs radio or screen")?;
                    o.view = Some(match v.to_str() {
                        Some("radio") => crate::settings::View::Radio,
                        Some("screen") => crate::settings::View::Screen,
                        _ => return Err(format!("--view: radio or screen, not {v:?}")),
                    });
                }
                Some("--model") => o.model = Some(args.next().ok_or("--model needs a file")?.into()),
                Some("--software-panel") => o.software_panel = true,
                Some("--direct3d") => o.direct3d = true,
                Some("--after") => {
                    let v = args.next().ok_or("--after needs a number of seconds")?;
                    o.after_s = v
                        .to_str()
                        .and_then(|s| s.parse().ok())
                        .filter(|s: &f64| s.is_finite() && *s >= 0.0)
                        .ok_or_else(|| format!("--after: not a number of seconds: {v:?}"))?;
                }
                Some("--press") => {
                    let v = args.next().ok_or("--press needs KEY@GUEST_SECONDS")?;
                    let press = v.to_str().and_then(Press::parse);
                    o.presses.push(press.ok_or_else(|| format!("--press: not KEY@GUEST_SECONDS[+HOLD]: {v:?}"))?);
                }
                Some("--tap") => {
                    let v = args.next().ok_or("--tap needs X,Y@GUEST_SECONDS")?;
                    let tap = v.to_str().and_then(Tap::parse);
                    o.taps.push(tap.ok_or_else(|| format!("--tap: not X,Y@GUEST_SECONDS[+HOLD]: {v:?}"))?);
                }
                // macOS passes -psn_... to an app opened from Finder on
                // older systems; it is not ours to reject.
                Some(s) if s.starts_with("-psn_") => {}
                _ => return Err(format!("unknown argument {arg:?}\n{USAGE}")),
            }
        }
        // A snapshot of a radio that never starts would wait forever.
        if o.lcd_snapshot.is_some() || o.window_snapshot.is_some() {
            o.start = true;
        }
        if o.lcd_snapshot.is_some() && o.window_snapshot.is_some() {
            return Err(format!("one snapshot at a time\n{USAGE}"));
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
    fn presses_name_a_key_and_a_guest_time_and_never_transmit() {
        let o = parse(&["--press", "POWER@3.5", "--press", "menu@10+0.2"]).unwrap();
        let press = |key: &str, at_s, hold_s| Press { key: key.into(), at_s, hold_s };
        assert_eq!(o.presses, [press("POWER", 3.5, 1.0), press("menu", 10.0, 0.2)]);
        assert!(parse(&["--press", "POWER@1+x"]).is_err());
        assert!(parse(&["--press", "POWER"]).is_err());
        assert!(parse(&["--press", "@3"]).is_err());
        for model in crate::radio::Model::ALL {
            let t = model.tables();
            assert!(press_key(t, "power").is_ok(), "{}", model.label());
            assert!(press_key(t, "NO_SUCH_KEY").unwrap_err().contains("no key"));
            for (id, name) in t.keys.iter().enumerate() {
                let refused = press_key(t, name).is_err();
                if t.transmit == Some(id as u8) || name.contains("PTT") || name.contains("TRANSMIT") || name.contains("TUNE") {
                    assert!(refused, "{} {name} must be refused", model.label());
                }
            }
        }
    }

    #[test]
    fn taps_name_a_pixel_and_a_guest_time() {
        let o = parse(&["--tap", "760,20@70", "--tap", "12,400@71.5+1"]).unwrap();
        let tap = |at, at_s, hold_s| Tap { at, at_s, hold_s };
        assert_eq!(o.taps, [tap((760, 20), 70.0, 0.15), tap((12, 400), 71.5, 1.0)]);
        for bad in ["760@70", "760,20", "-1,20@70", "a,b@1", "1,2@1+x"] {
            assert!(parse(&["--tap", bad]).is_err(), "{bad}");
        }
    }

    #[test]
    fn the_window_snapshot_view_and_model_are_for_this_run() {
        let o = parse(&["--window-snapshot", "w.png", "--view", "screen", "--model", "a b.ihvm", "--software-panel"]).unwrap();
        assert!(o.start, "a snapshot implies start");
        assert_eq!(o.window_snapshot, Some(PathBuf::from("w.png")));
        assert_eq!(o.view, Some(crate::settings::View::Screen));
        assert_eq!(o.model, Some(PathBuf::from("a b.ihvm")));
        assert!(o.software_panel);
        assert!(parse(&["--direct3d"]).unwrap().direct3d);
        assert_eq!(parse(&["--view", "radio"]).unwrap().view, Some(crate::settings::View::Radio));
        assert!(parse(&["--view", "3d"]).is_err());
        assert!(parse(&["--model"]).is_err());
        assert!(parse(&["--lcd-snapshot", "a.png", "--window-snapshot", "b.png"]).is_err());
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
