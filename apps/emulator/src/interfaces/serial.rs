//! The virtual serial port: what the radio's USB CI-V port is to a PC, so
//! a program set up for the real radio's COM port or /dev/ttyUSB0 only
//! needs a different port name.
//!
//! Linux and macOS: the emulator makes a pseudo-terminal itself
//! (posix_openpt) and keeps `<data folder>/<radio>-civ` pointing at its
//! /dev/pts/N (or /dev/ttysNNN), so a program's saved configuration keeps
//! working from one run to the next though the pts number does not. No
//! socat, no driver.
//!
//! Windows has no pseudo-terminals a COM program can open, so the user
//! installs com0com (a signed null-modem driver; README) and names one end
//! of a pair here; programs open the other end. Nothing is bundled.
//!
//! Baud rate, parity and DTR/RTS a program sets on its end mean nothing
//! here: they are the line settings of a cable that does not exist.
//! Connection state never keys anything (notes/ic7610-serial.md).
use super::bus::{pump, Duplex, Hub};
use super::{Running, Status, Wire};
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

/// Serve `wire` on a pty linked from `link` (Unix) or the COM port `com`
/// (Windows). A failure shows as the transport's error.
pub fn serve(hub: &Arc<Hub>, wire: Wire, link: &Path, com: &str) -> Running {
    let status = Arc::new(Status::default());
    let stop = Arc::new(AtomicBool::new(false));
    let mut running = Running::new(status.clone(), stop.clone());
    let Some(bus) = hub.attach(wire, false, status.clone()) else { return running };
    let port = match open(link, com) {
        Ok(p) => p,
        Err(e) => {
            status.fail(e);
            return running;
        }
    };
    status.begin(port.name());
    running.cleanup = port.cleanup();
    running.threads.push(std::thread::spawn(move || {
        let mut port = port;
        let _ = pump(&mut port, &bus, &status, &stop);
    }));
    running
}

#[cfg(unix)]
pub use pty::Pty as Port;
#[cfg(unix)]
fn open(link: &Path, _com: &str) -> Result<Port, String> {
    pty::Pty::open(link).map_err(|e| format!("pty: {e}"))
}

#[cfg(windows)]
pub use com::Com as Port;
#[cfg(windows)]
fn open(_link: &Path, com: &str) -> Result<Port, String> {
    let com = com.trim();
    if com.is_empty() {
        return Err("name the emulator's end of a com0com pair (README)".into());
    }
    com::Com::open(com).map_err(|e| format!("{com}: {e}"))
}

#[cfg(unix)]
mod pty {
    use super::Duplex;
    use std::ffi::CStr;
    use std::io;
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
    use std::path::{Path, PathBuf};

    pub struct Pty {
        master: OwnedFd,
        /// Held open for the pty's life. With no slave open anywhere a
        /// read of the master fails (EIO on Linux) every time a program
        /// closes the port, and the line settings revert; holding one
        /// keeps the port alive and raw between programs.
        slave: OwnedFd,
        path: String,
        link: PathBuf,
        linked: bool,
    }

    fn check(r: libc::c_int) -> io::Result<libc::c_int> {
        if r < 0 { Err(io::Error::last_os_error()) } else { Ok(r) }
    }

    impl Pty {
        pub fn open(link: &Path) -> io::Result<Pty> {
            // Safety: plain libc calls on fds this function owns; ptsname's
            // static buffer is copied before anything else can call it
            // (this is the only caller in the program).
            unsafe {
                let m = check(libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY))?;
                let master = OwnedFd::from_raw_fd(m);
                check(libc::grantpt(m))?;
                check(libc::unlockpt(m))?;
                let name = libc::ptsname(m);
                if name.is_null() {
                    return Err(io::Error::last_os_error());
                }
                let path = CStr::from_ptr(name).to_string_lossy().into_owned();
                let c = std::ffi::CString::new(path.clone()).unwrap();
                let s = check(libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY))?;
                let slave = OwnedFd::from_raw_fd(s);
                // Raw: no echo of what the radio sends back to it, no CR/LF
                // translation of CI-V's 0x0d bytes, no ^C or ^S taken as
                // signals or flow control. A program opening the port sets
                // its own (raw) settings over these.
                let mut t: libc::termios = std::mem::zeroed();
                check(libc::tcgetattr(s, &mut t))?;
                libc::cfmakeraw(&mut t);
                check(libc::tcsetattr(s, libc::TCSANOW, &t))?;
                // Never block a write: with no program reading, the line's
                // buffer fills and the radio's output is dropped (write).
                let flags = check(libc::fcntl(m, libc::F_GETFL))?;
                check(libc::fcntl(m, libc::F_SETFL, flags | libc::O_NONBLOCK))?;
                let mut pty = Pty { master, slave, path, link: link.to_path_buf(), linked: false };
                pty.linked = pty.make_link().is_ok();
                Ok(pty)
            }
        }

        /// Point `link` at this pty, replacing an old link (the last run's)
        /// but never a real file someone put there.
        fn make_link(&self) -> io::Result<()> {
            if let Some(dir) = self.link.parent() {
                std::fs::create_dir_all(dir)?;
            }
            match std::fs::symlink_metadata(&self.link) {
                Ok(m) if m.file_type().is_symlink() => std::fs::remove_file(&self.link)?,
                Ok(_) => return Err(io::ErrorKind::AlreadyExists.into()),
                Err(_) => {}
            }
            std::os::unix::fs::symlink(&self.path, &self.link)
        }

        pub fn name(&self) -> String {
            if self.linked { format!("{} -> {}", self.link.display(), self.path) } else { self.path.clone() }
        }

        /// The symlink goes when the port does, unless a later port has
        /// already taken it over.
        pub fn cleanup(&self) -> Option<Box<dyn FnOnce() + Send>> {
            let (link, path) = (self.link.clone(), PathBuf::from(&self.path));
            self.linked.then(|| {
                Box::new(move || {
                    if std::fs::read_link(&link).is_ok_and(|p| p == path) {
                        let _ = std::fs::remove_file(&link);
                    }
                }) as Box<dyn FnOnce() + Send>
            })
        }
    }

    impl Duplex for Pty {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let fd = self.master.as_raw_fd();
            let mut p = libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
            let ms = super::super::POLL.as_millis() as libc::c_int;
            // Safety: one pollfd, and a read into `buf`'s own length.
            unsafe {
                if libc::poll(&mut p, 1, ms) <= 0 || p.revents & libc::POLLIN == 0 {
                    return Ok(0);
                }
                let n = libc::read(fd, buf.as_mut_ptr().cast(), buf.len());
                if n < 0 {
                    let e = io::Error::last_os_error();
                    return if e.kind() == io::ErrorKind::WouldBlock { Ok(0) } else { Err(e) };
                }
                Ok(n as usize)
            }
        }
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            // Safety: writes from `data`'s own length; tcflush on our fd.
            unsafe {
                let n = libc::write(self.master.as_raw_fd(), data.as_ptr().cast(), data.len());
                if n < 0 || (n as usize) < data.len() {
                    // Nobody is reading. Throw the backlog away as well, so
                    // the next program to open the port does not start with
                    // seconds-old answers to somebody else's questions.
                    libc::tcflush(self.slave.as_raw_fd(), libc::TCIFLUSH);
                }
            }
            Ok(())
        }
    }

    #[cfg(test)]
    mod tests {
        use crate::interfaces::bus::{Hub, Wires};
        use crate::interfaces::Wire;
        use std::collections::VecDeque;
        use std::io::{Read, Write};
        use std::time::{Duration, Instant};

        struct Radio(VecDeque<u8>);
        impl Wires for Radio {
            fn civ_feed(&mut self, _: Wire, data: &[u8]) -> usize {
                if data.ends_with(&[0x04, 0xfd]) {
                    self.0.extend([0xfe, 0xfe, 0xe0, 0x94, 0x04, 0x01, 0x02, 0xfd]);
                }
                data.len()
            }
            fn civ_take(&mut self, _: Wire) -> Option<u8> {
                self.0.pop_front()
            }
        }

        fn dir(tag: &str) -> std::path::PathBuf {
            let d = std::env::temp_dir().join(format!("ohs-emu-pty-{tag}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            d
        }

        #[test]
        fn a_program_on_the_link_talks_to_the_radio_and_the_link_is_tidied() {
            let d = dir("talk");
            let link = d.join("ic7300-civ");
            // A stale link from a crashed run is replaced.
            std::fs::create_dir_all(&d).unwrap();
            std::os::unix::fs::symlink("/dev/pts/nowhere", &link).unwrap();
            let hub = std::sync::Arc::new(Hub::new(&[Wire::Usb], None));
            let port = super::super::serve(&hub, Wire::Usb, &link, "");
            assert!(port.status.error.lock().unwrap().is_none());
            assert!(std::fs::read_link(&link).unwrap().starts_with("/dev/"));
            let mut client = std::fs::OpenOptions::new().read(true).write(true).open(&link).unwrap();
            client.write_all(&[0xfe, 0xfe, 0x94, 0xe0, 0x04, 0xfd]).unwrap();
            let mut radio = Radio(VecDeque::new());
            let mut got = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(5);
            // The client's end is a terminal in raw mode: read what is there.
            while got.len() < 8 && Instant::now() < deadline {
                hub.service(&mut radio, 0);
                std::thread::sleep(Duration::from_millis(10));
                let mut p = libc::pollfd { fd: std::os::fd::AsRawFd::as_raw_fd(&client), events: libc::POLLIN, revents: 0 };
                if unsafe { libc::poll(&mut p, 1, 0) } > 0 {
                    let mut buf = [0; 64];
                    let n = client.read(&mut buf).unwrap();
                    got.extend_from_slice(&buf[..n]);
                }
            }
            assert_eq!(got, [0xfe, 0xfe, 0xe0, 0x94, 0x04, 0x01, 0x02, 0xfd], "no echo, no translation");
            assert!(port.status.in_use());
            // A program closing the port leaves it working for the next.
            drop(client);
            hub.service(&mut radio, 0);
            let mut again = std::fs::OpenOptions::new().read(true).write(true).open(&link).unwrap();
            again.write_all(&[0xfe, 0xfe, 0x94, 0xe0, 0x04, 0xfd]).unwrap();
            drop(port);
            assert!(std::fs::symlink_metadata(&link).is_err(), "the link went with the port");
            std::fs::remove_dir_all(&d).unwrap();
        }

        #[test]
        fn nobody_reading_never_blocks_the_bus() {
            let d = dir("idle");
            let hub = std::sync::Arc::new(Hub::new(&[Wire::Usb], None));
            let port = super::super::serve(&hub, Wire::Usb, &d.join("x-civ"), "");
            let mut radio = Radio(VecDeque::new());
            // Far more than a pty's buffer, with no program on the port.
            for _ in 0..20_000 {
                radio.0.extend([0xfe, 0xfe, 0xe0, 0x94, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0xfd]);
            }
            let started = Instant::now();
            for _ in 0..50 {
                hub.service(&mut radio, 0);
                std::thread::sleep(Duration::from_millis(2));
            }
            assert!(started.elapsed() < Duration::from_secs(5));
            drop(port);
            let _ = std::fs::remove_dir_all(&d);
        }
    }
}

#[cfg(windows)]
mod com {
    use super::Duplex;
    use std::fs::File;
    use std::io::{self, Read, Write};
    use std::os::windows::io::AsRawHandle;
    use windows_sys::Win32::Devices::Communication::{
        GetCommState, SetCommState, SetCommTimeouts, COMMTIMEOUTS, DCB, NOPARITY, ONESTOPBIT,
    };

    pub struct Com {
        file: File,
        name: String,
    }

    impl Com {
        pub fn open(name: &str) -> io::Result<Com> {
            // COM10 and up are reachable only through the device namespace.
            let path = if name.starts_with(r"\\.\") { name.to_string() } else { format!(r"\\.\{name}") };
            let file = std::fs::OpenOptions::new().read(true).write(true).open(&path)?;
            let h = file.as_raw_handle() as windows_sys::Win32::Foundation::HANDLE;
            // Safety: a live handle and structures of the right size.
            unsafe {
                // 8N1, binary, no flow control: a port last used by something
                // else may have been left with XON/XOFF eating 0x11/0x13.
                let mut dcb: DCB = std::mem::zeroed();
                dcb.DCBlength = std::mem::size_of::<DCB>() as u32;
                if GetCommState(h, &mut dcb) == 0 {
                    return Err(io::Error::last_os_error());
                }
                dcb.BaudRate = 19200;
                dcb.ByteSize = 8;
                dcb.Parity = NOPARITY;
                dcb.StopBits = ONESTOPBIT;
                dcb._bitfield = 1; // fBinary only
                if SetCommState(h, &dcb) == 0 {
                    return Err(io::Error::last_os_error());
                }
                // A read returns what has arrived, or after POLL with nothing.
                let t = COMMTIMEOUTS {
                    ReadIntervalTimeout: u32::MAX,
                    ReadTotalTimeoutMultiplier: u32::MAX,
                    ReadTotalTimeoutConstant: super::super::POLL.as_millis() as u32,
                    WriteTotalTimeoutMultiplier: 0,
                    WriteTotalTimeoutConstant: 200,
                };
                if SetCommTimeouts(h, &t) == 0 {
                    return Err(io::Error::last_os_error());
                }
            }
            Ok(Com { file, name: name.to_string() })
        }
        pub fn name(&self) -> String {
            self.name.clone()
        }
        pub fn cleanup(&self) -> Option<Box<dyn FnOnce() + Send>> {
            None
        }
    }

    impl Duplex for Com {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.file.read(buf)
        }
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            // A write timing out means nobody has the other end open; the
            // radio's output is dropped, as on a pty.
            let _ = self.file.write(data);
            Ok(())
        }
    }

    /// The COM path end to end, with a program on the pair's other end
    /// sending a mode read and expecting the answer. Ignored: it needs a
    /// real pair, OHS_TEST_COM naming this end: com0com on Windows, or
    /// under Wine a `dosdevices/comN` symlink to a pty whose master a
    /// script works (how it was run, 29 Dec).
    #[test]
    #[ignore = "requires OHS_TEST_COM, one end of a null-modem pair"]
    fn a_program_on_the_other_end_talks_to_the_radio() {
        use crate::interfaces::bus::{Hub, Wires};
        use crate::interfaces::Wire;
        use std::collections::VecDeque;
        use std::time::{Duration, Instant};
        struct Radio(VecDeque<u8>, bool);
        impl Wires for Radio {
            fn civ_feed(&mut self, _: Wire, data: &[u8]) -> usize {
                if data.ends_with(&[0x04, 0xfd]) {
                    self.1 = true;
                    self.0.extend([0xfe, 0xfe, 0xe0, 0x94, 0x04, 0x01, 0x02, 0xfd]);
                }
                data.len()
            }
            fn civ_take(&mut self, _: Wire) -> Option<u8> {
                self.0.pop_front()
            }
        }
        let com = std::env::var("OHS_TEST_COM").expect("OHS_TEST_COM");
        let hub = std::sync::Arc::new(Hub::new(&[Wire::Usb], None));
        let port = crate::interfaces::serial::serve(&hub, Wire::Usb, std::path::Path::new(""), &com);
        assert!(port.status.error.lock().unwrap().is_none(), "{:?}", port.status.error.lock().unwrap());
        let mut radio = Radio(VecDeque::new(), false);
        let wall = Instant::now();
        while !radio.1 {
            assert!(wall.elapsed() < Duration::from_secs(20), "no frame from the other end");
            hub.service(&mut radio, 0);
            std::thread::sleep(Duration::from_millis(10));
        }
        // Long enough for the answer to reach the other end.
        for _ in 0..100 {
            hub.service(&mut radio, 0);
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}
