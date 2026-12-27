// SPDX-License-Identifier: MIT
use super::*;
use std::{
    ffi::{CStr, CString, c_char, c_int, c_void},
    ptr, thread,
    time::{Duration, Instant},
};
// Runtime SONAME avoids requiring ALSA development files on offline hosts.
#[link(name = "libasound.so.2", kind = "dylib", modifiers = "+verbatim")]
unsafe extern "C" {
    fn snd_device_name_hint(
        card: c_int,
        iface: *const c_char,
        hints: *mut *mut *mut c_void,
    ) -> c_int;
    fn snd_device_name_get_hint(hint: *const c_void, id: *const c_char) -> *mut c_char;
    fn snd_device_name_free_hint(hints: *mut *mut c_void) -> c_int;
    fn snd_pcm_open(p: *mut *mut c_void, name: *const c_char, stream: c_int, mode: c_int) -> c_int;
    fn snd_pcm_set_params(
        p: *mut c_void,
        format: c_int,
        access: c_int,
        channels: u32,
        rate: u32,
        resample: c_int,
        latency: u32,
    ) -> c_int;
    fn snd_pcm_writei(p: *mut c_void, bytes: *const c_void, frames: usize) -> isize;
    fn snd_pcm_recover(p: *mut c_void, err: c_int, silent: c_int) -> c_int;
    fn snd_pcm_drop(p: *mut c_void) -> c_int;
    fn snd_pcm_close(p: *mut c_void) -> c_int;
    fn snd_strerror(err: c_int) -> *const c_char;
    fn free(p: *mut c_void);
}
fn error(code: c_int) -> io::Error {
    io::Error::other(
        unsafe { CStr::from_ptr(snd_strerror(code)) }
            .to_string_lossy()
            .into_owned(),
    )
}
pub fn devices() -> io::Result<Vec<Device>> {
    let mut out = vec![Device {
        id: "default".into(),
        name: "System default".into(),
    }];
    let mut hints = ptr::null_mut();
    let rc = unsafe { snd_device_name_hint(-1, c"pcm".as_ptr(), &mut hints) };
    if rc < 0 {
        return Err(error(rc));
    }
    if hints.is_null() {
        return Ok(out);
    }
    let mut at = hints;
    unsafe {
        while !(*at).is_null() {
            let get = |id: &CStr| {
                let s = snd_device_name_get_hint(*at, id.as_ptr());
                if s.is_null() {
                    return String::new();
                }
                let value = CStr::from_ptr(s).to_string_lossy().replace('\n', " ");
                free(s.cast());
                value
            };
            let id = get(c"NAME");
            let direction = get(c"IOID");
            let name = get(c"DESC");
            if !id.is_empty() && id != "default" && direction != "Input" {
                out.push(Device {
                    name: if name.is_empty() { id.clone() } else { name },
                    id,
                });
            }
            at = at.add(1);
        }
        snd_device_name_free_hint(hints);
    }
    Ok(out)
}
pub struct Output {
    pcm: *mut c_void,
    underruns: u64,
}
impl Output {
    pub fn open(id: &str) -> io::Result<Self> {
        let name = CString::new(id)?;
        let mut pcm = ptr::null_mut();
        let rc = unsafe { snd_pcm_open(&mut pcm, name.as_ptr(), 0, 1) };
        if rc < 0 {
            return Err(error(rc));
        }
        let out = Self { pcm, underruns: 0 };
        let rc = unsafe { snd_pcm_set_params(pcm, 2, 3, 2, 48_000, 1, 20_000) };
        if rc < 0 {
            return Err(error(rc));
        }
        Ok(out)
    }
    pub fn write(&mut self, pcm: &[i16]) -> io::Result<()> {
        if !pcm.len().is_multiple_of(2) {
            return Err(io::Error::other("unaligned stereo PCM"));
        }
        let end = Instant::now() + Duration::from_millis(250);
        let mut at = 0;
        while at < pcm.len() {
            let n = unsafe {
                snd_pcm_writei(self.pcm, pcm[at..].as_ptr().cast(), (pcm.len() - at) / 2)
            };
            if n > 0 {
                at += n as usize * 2;
                continue;
            }
            if Instant::now() >= end {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "audio device stopped consuming",
                ));
            }
            if n == -11 || n == 0 {
                thread::sleep(Duration::from_millis(1));
                continue;
            }
            self.underruns += 1;
            let rc = unsafe { snd_pcm_recover(self.pcm, n as c_int, 1) };
            if rc < 0 {
                return Err(error(rc));
            }
        }
        Ok(())
    }
    pub fn underruns(&self) -> u64 {
        self.underruns
    }
}
impl Drop for Output {
    fn drop(&mut self) {
        unsafe {
            snd_pcm_drop(self.pcm);
            snd_pcm_close(self.pcm);
        }
    }
}
