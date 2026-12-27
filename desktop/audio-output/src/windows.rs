// SPDX-License-Identifier: MIT
use super::*;
use std::{
    collections::VecDeque,
    ffi::c_void,
    ptr, thread,
    time::{Duration, Instant},
};
#[repr(C, packed(2))]
struct Format {
    tag: u16,
    channels: u16,
    rate: u32,
    bytes_sec: u32,
    align: u16,
    bits: u16,
    extra: u16,
}
#[repr(C)]
struct Header {
    data: *mut i16,
    length: u32,
    recorded: u32,
    user: usize,
    flags: u32,
    loops: u32,
    next: *mut Header,
    reserved: usize,
}
#[repr(C)]
struct Caps {
    mid: u16,
    pid: u16,
    version: u32,
    name: [u16; 32],
    formats: u32,
    channels: u16,
    reserved: u16,
    support: u32,
}
#[link(name = "winmm")]
unsafe extern "system" {
    fn waveOutGetNumDevs() -> u32;
    fn waveOutGetDevCapsW(id: usize, caps: *mut Caps, size: u32) -> u32;
    fn waveOutOpen(
        out: *mut *mut c_void,
        id: u32,
        format: *const Format,
        callback: usize,
        instance: usize,
        flags: u32,
    ) -> u32;
    fn waveOutPrepareHeader(out: *mut c_void, header: *mut Header, size: u32) -> u32;
    fn waveOutUnprepareHeader(out: *mut c_void, header: *mut Header, size: u32) -> u32;
    fn waveOutWrite(out: *mut c_void, header: *mut Header, size: u32) -> u32;
    fn waveOutReset(out: *mut c_void) -> u32;
    fn waveOutClose(out: *mut c_void) -> u32;
}
fn check(rc: u32) -> io::Result<()> {
    if rc == 0 {
        Ok(())
    } else {
        Err(io::Error::other(format!("waveOut error {rc}")))
    }
}
pub fn devices() -> io::Result<Vec<Device>> {
    let mut out = vec![Device {
        id: "default".into(),
        name: "System default".into(),
    }];
    for id in 0..unsafe { waveOutGetNumDevs() } {
        let mut caps: Caps = unsafe { std::mem::zeroed() };
        if unsafe { waveOutGetDevCapsW(id as usize, &mut caps, size_of::<Caps>() as u32) } == 0 {
            let n = caps.name.iter().position(|&c| c == 0).unwrap_or(32);
            out.push(Device {
                id: id.to_string(),
                name: String::from_utf16_lossy(&caps.name[..n]),
            });
        }
    }
    Ok(out)
}
struct Block {
    header: Box<Header>,
    _pcm: Box<[i16]>,
}
pub struct Output {
    handle: *mut c_void,
    queue: VecDeque<Block>,
}
impl Output {
    pub fn open(id: &str) -> io::Result<Self> {
        let id = if id == "default" {
            u32::MAX
        } else {
            id.parse().map_err(io::Error::other)?
        };
        let fmt = Format {
            tag: 1,
            channels: 2,
            rate: 48_000,
            bytes_sec: 192_000,
            align: 4,
            bits: 16,
            extra: 0,
        };
        let mut handle = ptr::null_mut();
        check(unsafe { waveOutOpen(&mut handle, id, &fmt, 0, 0, 0) })?;
        Ok(Self {
            handle,
            queue: VecDeque::new(),
        })
    }
    pub fn write(&mut self, pcm: &[i16]) -> io::Result<()> {
        if !pcm.len().is_multiple_of(2) {
            return Err(io::Error::other("unaligned stereo PCM"));
        }
        let end = Instant::now() + Duration::from_millis(250);
        loop {
            while self
                .queue
                .front()
                .is_some_and(|b| unsafe { ptr::read_volatile(&b.header.flags) } & 1 != 0)
            {
                let mut block = self.queue.pop_front().unwrap();
                check(unsafe {
                    waveOutUnprepareHeader(
                        self.handle,
                        &mut *block.header,
                        size_of::<Header>() as u32,
                    )
                })?;
            }
            if self.queue.len() < 2 {
                break;
            }
            if Instant::now() >= end {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "audio device stopped consuming",
                ));
            }
            thread::sleep(Duration::from_millis(1));
        }
        let mut data = pcm.to_vec().into_boxed_slice();
        let mut header = Box::new(Header {
            data: data.as_mut_ptr(),
            length: (data.len() * 2) as u32,
            recorded: 0,
            user: 0,
            flags: 0,
            loops: 0,
            next: ptr::null_mut(),
            reserved: 0,
        });
        check(unsafe {
            waveOutPrepareHeader(self.handle, &mut *header, size_of::<Header>() as u32)
        })?;
        let rc = unsafe { waveOutWrite(self.handle, &mut *header, size_of::<Header>() as u32) };
        if rc != 0 {
            unsafe {
                waveOutUnprepareHeader(self.handle, &mut *header, size_of::<Header>() as u32);
            }
            return check(rc);
        }
        self.queue.push_back(Block { header, _pcm: data });
        Ok(())
    }
    pub fn underruns(&self) -> u64 {
        0
    }
}
impl Drop for Output {
    fn drop(&mut self) {
        unsafe {
            waveOutReset(self.handle);
            for b in &mut self.queue {
                waveOutUnprepareHeader(self.handle, &mut *b.header, size_of::<Header>() as u32);
            }
            waveOutClose(self.handle);
        }
    }
}
