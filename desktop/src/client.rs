use crate::{
    image::{Geometry, MAX_FRAME, MAX_IMAGE, crc32, invalid, valid_tag},
    panel,
};
use std::{
    io::{self, BufRead, BufReader, Read, Write},
    net::{IpAddr, SocketAddr, TcpStream},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone, Debug)]
pub struct Info {
    pub raw: String,
    pub tag: String,
    pub radio: String,
    pub lcd: Geometry,
    pub network: Option<Network>,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Network {
    pub layout: String,
    pub builtin_addr: String,
    pub builtin_role: String,
    pub usb_addr: String,
    pub usb_role: String,
    pub usb_state: String,
    pub usb_speed: String,
    pub debug_addr: Option<IpAddr>,
    pub radio_addr: String,
}
impl Network {
    fn parse(raw: &str) -> Option<Self> {
        let value = |key| {
            raw.split_ascii_whitespace()
                .find_map(|w| w.strip_prefix(key))
        };
        Some(Self {
            layout: value("layout=")?.into(),
            builtin_addr: value("builtin_addr=").unwrap_or("0.0.0.0").into(),
            builtin_role: value("builtin_role=").unwrap_or("debug+radio").into(),
            usb_addr: value("usb_addr=").unwrap_or("0.0.0.0").into(),
            usb_role: value("usb_role=").unwrap_or("off").into(),
            usb_state: value("usb_eth=").unwrap_or("absent").into(),
            usb_speed: value("usb_speed=").unwrap_or("0").into(),
            debug_addr: value("debug_addr=")
                .and_then(|a| a.parse::<IpAddr>().ok())
                .filter(|a| !a.is_unspecified()),
            radio_addr: value("radio_addr=").unwrap_or("0.0.0.0").into(),
        })
    }
}
impl Info {
    /// None covers older images and malformed/unsupported advertisements.
    /// Zero explicitly means the running image has no speaker stream.
    pub fn audio_channels(&self) -> Option<u8> {
        self.raw.split_ascii_whitespace()
            .find_map(|w| w.strip_prefix("audio_channels="))
            .and_then(|n| n.parse().ok())
            .filter(|&n| n <= 2)
    }
    pub fn parse(raw: String) -> io::Result<Self> {
        let value = |key: &str| {
            raw.split_ascii_whitespace()
                .skip(1)
                .find_map(|w| w.strip_prefix(key))
                .ok_or_else(|| invalid(format!("info lacks {key}")))
        };
        success(&raw)?;
        let tag = value("tag=")?.to_owned();
        let radio = value("radio=")?.to_ascii_lowercase().replace('-', "");
        let g: Vec<usize> = value("lcd=")?
            .split(',')
            .map(|s| s.parse().map_err(|_| invalid("bad LCD geometry")))
            .collect::<io::Result<_>>()?;
        if g.len() != 3 {
            return Err(invalid("bad LCD geometry"));
        }
        Ok(Self {
            tag,
            radio,
            lcd: Geometry {
                width: g[0],
                height: g[1],
                stride: g[2],
            },
            network: Network::parse(&raw),
            raw,
        })
    }
}

fn success(reply: &str) -> io::Result<()> {
    if reply == "ok" || reply.starts_with("ok ") {
        Ok(())
    } else {
        Err(invalid(reply))
    }
}

// A bounded line reader keeps a broken peer from allocating without limit,
// and BufReader preserves binary bytes received with the header in one packet.
fn line<R: Read>(s: &mut BufReader<R>) -> io::Result<String> {
    let mut b = Vec::new();
    s.take(4097).read_until(b'\n', &mut b)?;
    if b.len() > 4096 || b.last() != Some(&b'\n') {
        return Err(invalid("missing or oversized reply line"));
    }
    String::from_utf8(b)
        .map(|s| s.trim_end_matches(['\r', '\n']).to_owned())
        .map_err(|_| invalid("reply is not UTF-8"))
}
fn ask<S: Read + Write>(s: &mut BufReader<S>, command: &str) -> io::Result<String> {
    writeln!(s.get_mut(), "{command}")?;
    let reply = line(s)?;
    success(&reply)?;
    Ok(reply)
}

#[derive(Clone)]
pub struct Client {
    pin: String,
    auth_raw:Arc<AtomicBool>,
    ctl: SocketAddr,
    fp: SocketAddr,
    pointer: SocketAddr,
    stop: Arc<AtomicBool>,
    pub retry_delay: Duration,
}
impl Client {
    pub fn with_pin(mut self,pin:String)->Self{self.set_pin(pin);self}
    pub fn set_pin(&mut self,pin:String){self.auth_raw.store(!pin.is_empty(),Ordering::Relaxed);self.pin=pin;}
    fn authenticate(&self,s:&mut BufReader<TcpStream>)->io::Result<()> {authenticate_io(s.get_mut(),&self.pin)}
    pub fn host_settings(&self)->io::Result<crate::settings::Snapshot>{Ok(crate::settings::Snapshot::parse(&ask(&mut self.connect(self.ctl)?,"settings get")?))}
    pub fn host_command(&self,command:&str)->io::Result<String>{
        if command.len()>700||command.bytes().any(|b|!(32..=126).contains(&b)){return Err(invalid("invalid settings request"));}
        let mut s=self.connect(self.ctl)?;
        if command=="system reset confirm" {ask(&mut s,"system reset").map_err(|_|invalid("could not arm settings reset"))?;}
        writeln!(s.get_mut(),"{command}")?;
        let response=line(&mut s)?;
        if response=="ok"||response.starts_with("ok "){Ok(if command.starts_with("access pin ")||command.starts_with("access token "){"ok access saved".into()}else{response})}else{Err(invalid("settings rejected; check the values and access credentials"))}
    }
    pub fn wifi_snapshot(&self) -> io::Result<crate::wifi::Snapshot> {
        use crate::wifi;
        let status = wifi::Status::parse(&ask(&mut self.connect(self.ctl)?, "wifi status")?)?;
        let list = ask(&mut self.connect(self.ctl)?, "wifi list")?;
        let saved = list.split_ascii_whitespace().skip(1).map(wifi::unhex).collect::<io::Result<Vec<_>>>()?;
        if saved.len() > 8 { return Err(invalid("too many saved networks")); }
        let (scanning, networks) = wifi::scan(&ask(&mut self.connect(self.ctl)?, "wifi scan results")?)?;
        Ok(wifi::Snapshot { status, saved, scanning, networks })
    }
    pub fn wifi_scan(&self) -> io::Result<()> {
        ask(&mut self.connect(self.ctl)?, "wifi scan")?; Ok(())
    }
    pub fn wifi_forget(&self, ssid: &[u8]) -> io::Result<()> {
        if !(1..=32).contains(&ssid.len()) { return Err(invalid("invalid SSID")); }
        ask(&mut self.connect(self.ctl)?, &format!("wifi forget hex:{}", crate::wifi::hex(ssid)))?; Ok(())
    }
    fn wifi_secret(&self, verb: &str, mut body: Vec<u8>) -> io::Result<()> {
        let result = (|| {
            let mut s = self.connect(self.ctl)?;
            writeln!(s.get_mut(), "wifi {verb} {}", body.len())?;
            s.get_mut().write_all(&body)?;
            let reply = line(&mut s)?;
            if reply == "ok saved" { Ok(()) } else {
                // An old/broken peer may echo requests in an error. A key
                // transaction never forwards peer text to the UI or log.
                Err(invalid("Wi-Fi settings rejected; check country, key length and the eight-network limit"))
            }
        })();
        body.fill(0); result
    }
    pub fn wifi_add(&self, country: [u8;2], ssid: &[u8], key: &[u8]) -> io::Result<()> {
        self.wifi_secret("add", crate::wifi::body(country, ssid, key)?)
    }
    pub fn wifi_ap_key(&self, key: &[u8]) -> io::Result<()> {
        if key.is_empty() { return Err(invalid("recovery AP requires WPA2")); }
        crate::wifi::body(*b"GB", b"recovery", key)?;
        self.wifi_secret("ap-key", key.to_vec())
    }
    pub fn new(ip: IpAddr) -> Self {
        Self::with_ports(
            SocketAddr::new(ip, 7305),
            SocketAddr::new(ip, 7302),
            SocketAddr::new(ip, 7303),
        )
    }
    pub fn with_ports(ctl: SocketAddr, fp: SocketAddr, pointer: SocketAddr) -> Self {
        Self {
            pin:String::new(),auth_raw:Arc::new(AtomicBool::new(false)),
            ctl,
            fp,
            pointer,
            stop: Arc::new(AtomicBool::new(false)),
            retry_delay: Duration::from_millis(500),
        }
    }
    pub fn cancel(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
    pub fn cancelled(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }
    pub fn pause(&self, duration: Duration) -> io::Result<()> {
        let end = std::time::Instant::now() + duration;
        loop {
            if self.cancelled() {
                return Err(io::Error::new(io::ErrorKind::Interrupted, "disconnected"));
            }
            let left = end.saturating_duration_since(std::time::Instant::now());
            if left.is_zero() {
                return Ok(());
            }
            thread::sleep(left.min(Duration::from_millis(50)));
        }
    }
    fn connect(&self, addr: SocketAddr) -> io::Result<BufReader<TcpStream>> {
        for attempt in 0..=20 {
            self.pause(Duration::ZERO)?;
            match TcpStream::connect_timeout(&addr, Duration::from_secs(3)) {
                Ok(s) => {
                    s.set_read_timeout(Some(Duration::from_secs(3)))?;
                    s.set_write_timeout(Some(Duration::from_secs(3)))?;
                    let mut s=BufReader::new(s);
                    if addr.port()==self.ctl.port()||self.auth_raw.load(Ordering::Relaxed){self.authenticate(&mut s)?;}
                    return Ok(s);
                }
                Err(e) if e.kind() == io::ErrorKind::ConnectionRefused && attempt < 20 => {
                    self.pause(self.retry_delay)?
                }
                Err(e) => return Err(e),
            }
        }
        unreachable!()
    }
    /// Follow the advertised debug endpoint for every desktop operation,
    /// retaining test/alternate ports and the shared cancellation token.
    pub fn follow_debug(&mut self, info: &Info) {
        self.auth_raw.store(info.raw.split_ascii_whitespace().any(|w|w=="access=pin"),Ordering::Relaxed);
        if let Some(ip) = info.network.as_ref().and_then(|n| n.debug_addr) {
            self.ctl.set_ip(ip);
            self.fp.set_ip(ip);
            self.pointer.set_ip(ip);
        }
    }
    pub fn set_layout(&mut self, split: bool) -> io::Result<Info> {
        ask(
            &mut self.connect(self.ctl)?,
            if split {
                "net layout split"
            } else {
                "net layout single"
            },
        )?;
        let info = self.info()?;
        self.follow_debug(&info);
        self.info()
    }
    /// A single bounded, authenticated control transaction for feature models.
    pub fn ask(&self, command: &str) -> io::Result<String> {
        if command.is_empty() || command.len() > 512 || command.chars().any(char::is_control) {
            return Err(invalid("invalid control command"));
        }
        ask(&mut self.connect(self.ctl)?, command)
    }
    /// Diagnostic commands can return either a status line or a CRC-framed body.
    /// Only the typed debug model constructs these requests.
    pub(crate) fn debug_reply(&self, command: &str, exact: Option<usize>) -> io::Result<Vec<u8>> {
        crate::debug::reply(&mut self.connect(self.ctl)?, command, exact)
    }
    pub fn info(&self) -> io::Result<Info> {
        Info::parse(ask(&mut self.connect(self.ctl)?, "info")?)
    }
    // Switching crosses resets. Each attempt shares the operation's deadline,
    // rather than spending the normal connection retry budget on every poll.
    pub(crate) fn ask_until(&self, command: &str, end: Instant) -> io::Result<String> {
        let s = loop {
            self.pause(Duration::ZERO)?;
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "board did not answer in time",
                ));
            }
            match TcpStream::connect_timeout(&self.ctl, left.min(Duration::from_secs(3))) {
                Ok(s) => break s,
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::ConnectionRefused | io::ErrorKind::TimedOut
                    ) =>
                {
                    self.pause(
                        self.retry_delay
                            .min(end.saturating_duration_since(Instant::now())),
                    )?;
                }
                Err(e) => return Err(e),
            }
        };
        let timeout = end
            .saturating_duration_since(Instant::now())
            .min(Duration::from_secs(3));
        if timeout.is_zero() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "board did not answer in time",
            ));
        }
        s.set_read_timeout(Some(timeout))?;
        s.set_write_timeout(Some(timeout))?;
        let mut s=BufReader::new(s);self.authenticate(&mut s)?;
        ask(&mut s, command)
    }
    pub fn radios(&self) -> io::Result<Vec<String>> {
        let bytes = self.fetch("card ls radios", 65536)?;
        let text = String::from_utf8(bytes).map_err(|_| invalid("card listing is not UTF-8"))?;
        let mut radios: Vec<String> = text
            .lines()
            .filter_map(|line| {
                let name = line.split_ascii_whitespace().next()?.to_ascii_lowercase();
                let name = name.strip_suffix(".img")?;
                crate::radio::known(name).then(|| name.to_owned())
            })
            .collect();
        radios.sort();
        radios.dedup();
        Ok(radios)
    }
    pub fn iq_list(&self) -> io::Result<Vec<crate::iq::Recording>> {
        let mut socket=self.connect(self.ctl)?;
        iq_list_on(&mut socket)
    }
    pub fn iq_status(&self) -> io::Result<String> { ask(&mut self.connect(self.ctl)?,"iq status") }
    pub fn iq_play(&self,path:&str)->io::Result<()> {
        if path.is_empty() || path.len()>192 || path.bytes().any(|b|b<32) {return Err(invalid("invalid recording path"));}
        ask(&mut self.connect(self.ctl)?,&format!("iq play {path}"))?;Ok(())
    }
    pub fn iq_stop(&self)->io::Result<()> {ask(&mut self.connect(self.ctl)?,"iq stop")?;Ok(())}
    fn read(&self, region: &str, length: usize) -> io::Result<Vec<u8>> {
        if length > MAX_FRAME {
            return Err(invalid("read too large"));
        }
        self.fetch(&format!("read {region} 0 {length}"), length)
    }
    fn fetch(&self, command: &str, limit: usize) -> io::Result<Vec<u8>> {
        let mut s = self.connect(self.ctl)?;
        let reply = ask(&mut s, command)?;
        let words: Vec<_> = reply.split_ascii_whitespace().collect();
        let length = words.get(1).and_then(|n| n.parse::<usize>().ok());
        if words.len() != 3
            || length.is_none_or(|n| n > limit || (command.starts_with("read ") && n != limit))
        {
            return Err(invalid("read length mismatch"));
        }
        let length = length.unwrap();
        let sum = u32::from_str_radix(words[2], 16).map_err(|_| invalid("invalid read CRC"))?;
        let mut data = vec![0; length];
        s.read_exact(&mut data)?;
        if crc32(&data) != sum {
            return Err(invalid(
                "read CRC mismatch (frame may have changed; retry next poll)",
            ));
        }
        Ok(data)
    }
    /// Password is a length-delimited body, never a command or status.
    pub fn set_rsba1_login(&self, user: &str, password: &str) -> io::Result<()> {
        if user.is_empty() || user.len()>16 || !user.bytes().all(|b| (33..=126).contains(&b))
            || password.is_empty() || password.len()>16 || !password.bytes().all(|b| (32..=126).contains(&b)) {
            return Err(invalid("Login must be 1 to 16 printable ASCII bytes; username has no spaces"));
        }
        let mut s = self.connect(self.ctl)?;
        writeln!(s.get_mut(),"rsba1 user {user} {}",password.len())?;
        s.get_mut().write_all(password.as_bytes())?;
        // A peer's response cannot echo secrets into the desktop's status.
        let response = line(&mut s).map_err(|_| invalid("RS-BA1 login request failed"))?;
        if response == "ok rsba1 login saved" { Ok(()) }
        else { Err(invalid("RS-BA1 login was not saved; check feature and card")) }
    }
    pub fn lcd(&self, g: Geometry) -> io::Result<Vec<u8>> {
        g.decode(&self.read("lcd", g.byte_len()?)?)
    }
    pub fn log(&self) -> io::Result<Vec<u8>> {
        // Current Pi rings expose a fixed 64 KiB snapshot. Older/shorter
        // rings report their size in the range error; retry that size once.
        match self.read("log", 65536) {
            Err(e) => {
                let message = e.to_string();
                if let Some(n) = message
                    .strip_prefix("err out of range (size ")
                    .and_then(|s| s.strip_suffix(')'))
                    .and_then(|s| s.parse::<usize>().ok())
                    .filter(|&n| n > 0 && n < 65536)
                {
                    self.read("log", n)
                } else {
                    Err(e)
                }
            }
            result => result,
        }
    }
    pub fn panel_leds(&self) -> io::Result<radio3d::leds::Leds> {
        panel::parse_leds(&self.ask("panel status")?)
    }

    pub fn press(&self, radio: &str, name: &str, ms: u32) -> io::Result<()> {
        if panel::refused(name) {
            return Err(invalid("refused: nothing may transmit"));
        }
        let p = panel::for_radio(radio).ok_or_else(|| invalid("unknown radio"))?;
        if !p.keys.contains(&name) || !(1..=1500).contains(&ms) {
            return Err(invalid("unknown key or press duration"));
        }
        let mut s = self.connect(self.fp)?;
        // Press replies immediately. Keep this client until the guest's
        // timer releases the key: a new fpctl client can reset its timers.
        let result = (|| {
            ask(&mut s, &format!("press {name} {ms}"))?;
            let until = std::time::Instant::now() + Duration::from_secs(10);
            loop {
                let status = ask(&mut s, "status")?;
                let keys = status
                    .split_ascii_whitespace()
                    .find_map(|w| w.strip_prefix("keys="))
                    .ok_or_else(|| invalid("status lacks keys"))?;
                if !keys.split(',').any(|k| k == name) {
                    return Ok(());
                }
                if std::time::Instant::now() >= until {
                    return Err(invalid("key release timed out"));
                }
                self.pause(Duration::from_millis(50))?;
            }
        })();
        // Even on a stalled guest or cancellation, explicitly release the key.
        let release = ask(&mut s, &format!("key {name} 0"));
        result.and(release.map(|_| ()))
    }
    pub fn turn(&self, radio: &str, name: &str, counts: i32) -> io::Result<()> {
        let p = panel::for_radio(radio).ok_or_else(|| invalid("unknown radio"))?;
        if !tx_guard::panel("enc", &[name], Some(name)) || !p.encoders.contains(&name) || counts.abs_diff(0) > 100 {
            return Err(invalid("unknown or refused encoder/count"));
        }
        ask(&mut self.connect(self.fp)?, &format!("enc {name} {counts}"))?;
        Ok(())
    }
    pub fn tap(&self, g: Geometry, x: usize, y: usize) -> io::Result<()> {
        g.byte_len()?;
        if x >= g.width || y >= g.height {
            return Err(invalid("tap outside LCD"));
        }
        if !tx_guard::panel("tap", &[], None) {
            return Err(invalid("refused: TX safety: touchscreen context is unaudited"));
        }
        ask(&mut self.connect(self.fp)?, &format!("tap {x} {y}"))?;
        Ok(())
    }
    pub fn picker_tap(&self, g: Geometry, x: usize, y: usize) -> io::Result<()> {
        g.byte_len()?;
        if x >= g.width || y >= g.height {
            return Err(invalid("tap outside LCD"));
        }
        // The picker consumes framebuffer pixels directly (800x480 on
        // the touchscreen), already mapped from the scaled image by the UI.
        // TCP 7303 publishes POINTER; unlike fpctl, it sends no replies.
        let mut s = self.connect(self.pointer)?;
        s.get_mut().set_nodelay(true)?;
        writeln!(s.get_mut(), "pointer {x} {y} down")?;
        let held = self.pause(Duration::from_millis(100));
        // Release on the same connection even when the pause is cancelled.
        let release = writeln!(s.get_mut(), "pointer {x} {y} up");
        held.and(release)
    }
    pub fn boot(&self, current_tag: &str, data: &[u8]) -> io::Result<()> {
        if !valid_tag(current_tag) || data.is_empty() || data.len() > MAX_IMAGE {
            return Err(invalid("invalid boot tag or size"));
        }
        let mut s = self.connect(self.ctl)?;
        s.get_mut()
            .set_read_timeout(Some(Duration::from_secs(30)))?;
        s.get_mut()
            .set_write_timeout(Some(Duration::from_secs(30)))?;
        writeln!(
            s.get_mut(),
            "boot {} {:08x} {current_tag}",
            data.len(),
            crc32(data)
        )?;
        s.get_mut().write_all(data)?;
        let reply = line(&mut s)?;
        if reply != "ok booting" {
            return Err(invalid(reply));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn role_info_preserves_old_images_and_follows_debug_for_control_and_panel() {
        let old = Info::parse("ok tag=t radio=IC-7300 lcd=480,272,960".into()).unwrap();
        assert_eq!(old.radio, "ic7300");
        assert!(old.network.is_none());
        let info = Info::parse("ok tag=t radio=IC-9700 lcd=480,272,960 layout=split builtin_role=debug builtin_addr=192.0.2.10 usb_role=radio usb_addr=192.0.2.11 usb_eth=down usb_speed=0 debug_addr=192.0.2.10 radio_addr=0.0.0.0".into()).unwrap();
        assert_eq!(info.radio, "ic9700");
        let network = info.network.as_ref().unwrap();
        assert_eq!(network.usb_role, "radio");
        assert_eq!(network.usb_state, "down");
        let mut c = Client::new("192.0.2.11".parse().unwrap());
        c.follow_debug(&info);
        assert_eq!(c.ctl.to_string(), "192.0.2.10:7305");
        assert_eq!(c.fp.to_string(), "192.0.2.10:7302");
        c.follow_debug(&old);
        assert_eq!(c.ctl.to_string(), "192.0.2.10:7305");
    }
}

fn iq_list_on<S: Read + Write>(socket: &mut BufReader<S>) -> io::Result<Vec<crate::iq::Recording>> {
    let _=ask(socket,"iq ls")?;
    let mut recordings=Vec::new();
    loop {
        let row=line(socket)?;
        if row=="." {return Ok(recordings);}
        if recordings.len()==512 {return Err(invalid("I/Q catalogue too large"));}
        recordings.push(crate::iq::Recording::parse(&row)?);
    }
}
#[cfg(test)]
mod iq_tests {
    use super::*;
    struct Replay {response:io::Cursor<Vec<u8>>,sent:Vec<u8>}
    impl Read for Replay {fn read(&mut self,b:&mut[u8])->io::Result<usize> {self.response.read(b)}}
    impl Write for Replay {
        fn write(&mut self,b:&[u8])->io::Result<usize> {self.sent.extend(b);Ok(b.len())}
        fn flush(&mut self)->io::Result<()> {Ok(())}
    }
    fn replay(s:&str)->BufReader<Replay> {BufReader::new(Replay {response:io::Cursor::new(s.as_bytes().to_vec()),sent:Vec::new()})}
    #[test]
    fn usb_catalogue_uses_framed_lines_preserves_spaces_and_filters_coverage() {
        let mut s=replay("ok iq list omitted=0\nready\t14045000\t11999\tKiwi/20m CW.wav\t\nunavailable\t0\t0\tunknown.wav\tcentre frequency missing\n.\n");
        let rows=iq_list_on(&mut s).unwrap();assert_eq!(s.get_ref().sent,b"iq ls\n");assert_eq!(rows.len(),2);assert_eq!(rows[0].path,"Kiwi/20m CW.wav");assert!(rows[0].covers("ic7300"));assert!(!rows[0].covers("ic9700"));assert!(rows[1].covers("ic9700"));assert!(!rows[1].ready);assert_eq!(rows[1].reason,"centre frequency missing");
    }
    #[test]
    fn usb_catalogue_refuses_truncation_changed_catalogues_and_bad_rows() {
        for reply in ["ok iq list\nready\t1\t12000\ta.wav\t\n", "ok iq list\nchanged; repeat iq ls\n.\n", "ok iq list\nbad row\n.\n", "err USB unavailable\n"] {assert!(iq_list_on(&mut replay(reply)).is_err());}
    }
}

/// Shared by control, CI-V and GDB. Read exactly the auth line so binary
/// protocol bytes following it remain in the stream. Never echo peer text.
pub fn authenticate_io<S:Read+Write>(s:&mut S,pin:&str)->io::Result<()> {
    if pin.is_empty(){return Ok(());}
    if pin.len()>64||!pin.bytes().all(|b|(32..=126).contains(&b)){return Err(invalid("invalid control PIN/passphrase"));}
    writeln!(s,"auth {pin}")?;
    let mut reply=Vec::new();for _ in 0..128 {let mut b=[0];if s.read_exact(&mut b).is_err(){return Err(invalid("control authentication failed or rate limited"));}reply.push(b[0]);if b[0]==b'\n'{break;}}
    if reply!=b"ok authenticated\n"{return Err(invalid("control authentication failed or rate limited"));}Ok(())
}
