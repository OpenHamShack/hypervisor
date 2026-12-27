// SPDX-License-Identifier: MIT
//! Receive-only native audio output, implemented in Rust with OS audio APIs.
//! Fixed stereo s16le at 48 kHz. No capture API or external assets.
use std::io;
#[derive(Clone, Debug)]
pub struct Device {
    pub id: String,
    pub name: String,
}
#[cfg(target_os = "linux")]
#[path = "linux.rs"]
mod native;
#[cfg(windows)]
#[path = "windows.rs"]
mod native;
#[cfg(target_os = "macos")]
#[path = "macos.rs"]
mod native;
#[cfg(any(target_os = "macos", test))]
mod queue;
#[cfg(not(any(target_os = "linux", windows, target_os = "macos")))]
mod native {
    use super::*;
    pub fn devices() -> io::Result<Vec<Device>> {
        Err(io::Error::other("Audio output supports Linux, Windows and macOS"))
    }
    pub struct Output;
    impl Output {
        pub fn open(_: &str) -> io::Result<Self> {
            Err(io::Error::other("Audio output supports Linux, Windows and macOS"))
        }
        pub fn write(&mut self, _: &[i16]) -> io::Result<()> {
            Ok(())
        }
        pub fn underruns(&self) -> u64 {
            0
        }
    }
}
pub use native::{Output, devices};

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;
    #[test]
    fn alsa_null_output_accepts_stereo_pcm_and_rejects_half_frames() {
        let mut output = Output::open("null").unwrap();
        output.write(&[1000, -1000].repeat(480)).unwrap();
        assert!(output.write(&[1]).is_err());
        assert_eq!(output.underruns(), 0);
    }
    #[test]
    fn invalid_device_name_is_rejected_before_ffi() {
        assert!(Output::open("bad\0name").is_err());
    }
}
