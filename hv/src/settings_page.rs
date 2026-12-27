//! Touch front end. Every save is queued to core 3's command engine.
use crate::settings_canvas::{Scene, Surface};
use bcm2710_net::{ctl, settings as host};
use cardstore::settings::{Settings, Text};
use core::{fmt::Write, sync::atomic::Ordering};
use input::{
    flat::Rect,
    keyboard::{Event, Key, Keyboard},
    settings::{self, Canvas, Layout, Taps, Target},
    share::PointerWord,
};
struct Line<const N: usize> {
    b: [u8; N],
    n: usize,
}
impl<const N: usize> Line<N> {
    fn new() -> Self {
        Self { b: [0; N], n: 0 }
    }
    fn bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
    fn str(&self) -> &str {
        core::str::from_utf8(self.bytes()).unwrap_or("")
    }
}
impl<const N: usize> Write for Line<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        if s.len() > N - self.n {
            return Err(core::fmt::Error);
        }
        self.b[self.n..self.n + s.len()].copy_from_slice(s.as_bytes());
        self.n += s.len();
        Ok(())
    }
}
#[derive(Clone, Copy)]
enum Edit {
    Command(Text<128>),
    LoginUser,
    LoginPassword,
    WifiSsid,
    WifiCountry,
    WifiPassword,
}
pub struct Page {
    l: Layout,
    taps: Taps,
    section: Option<usize>,
    first: usize,
    sub: u8,
    selected: usize,
    keyboard: Option<(Keyboard, Edit)>,
    user: Text<32>,
    country: Text<2>,
    saved: Text<2048>,
    scan: Text<4096>,
    message: Text<2048>,
    sequence: u32,
    busy: bool,
    query: u8,
    armed: Option<(u8, u64)>,
    scene: Scene,
    drawn: bool,
    pub redraws: u64,
    poll_at: u64,
    pub done: bool,
}
impl Page {
    pub fn new(display: (u32, u32), p: &PointerWord) -> Self {
        Self {
            l: Layout::new(display),
            taps: Taps::new(p),
            section: None,
            first: 0,
            sub: 0,
            selected: 0,
            keyboard: None,
            user: Text::empty(),
            country: Text::new("GB").unwrap(),
            saved: Text::empty(),
            scan: Text::empty(),
            message: Text::empty(),
            sequence: host::result().0,
            busy: false,
            query: 0,
            armed: None,
            scene: Scene::new(),
            drawn: false,
            redraws: 0,
            poll_at: 0,
            done: false,
        }
    }
    fn send(&mut self, line: &[u8], body: &[u8], query: u8) {
        if self.busy {
            return;
        }
        self.sequence = host::result().0;
        if host::request(line, body) {
            self.busy = true;
            self.query = query;
            if query != 2 { self.message = Text::new("Working...").unwrap(); }
        } else {
            self.message = Text::new("Busy; try again").unwrap();
        }
    }
    fn edit(&mut self, prefix: &str, value: &str, secret: bool) {
        if let Ok(prefix) = Text::new(prefix) {
            self.keyboard = Some((
                Keyboard::new(
                    value.as_bytes(),
                    if prefix.as_str() == "update url " {160} else if prefix.as_str() == "access token " {
                        64
                    } else {
                        192
                    },
                    secret,
                ),
                Edit::Command(prefix),
            ));
            self.message = Text::empty();
        }
    }
    fn form(&mut self, kind: Edit, limit: usize, secret: bool) {
        let initial = if matches!(kind, Edit::WifiCountry) {
            self.country.as_str().as_bytes()
        } else {
            b""
        };
        self.keyboard = Some((Keyboard::new(initial, limit, secret), kind));
        self.message = Text::empty();
    }
    fn confirmed(&mut self, id: u8, now: u64) -> bool {
        if self
            .armed
            .is_some_and(|(i, t)| i == id && now.saturating_sub(t) <= 4000)
        {
            self.armed = None;
            true
        } else {
            self.armed = Some((id, now));
            self.message = Text::new("Tap again within 4 seconds to confirm").unwrap();
            false
        }
    }
    pub fn step(&mut self, surface: &mut Surface, p: &PointerWord, now: u64, live: bool, flip: impl FnOnce(u32) -> bool) {
        let (seq, reply) = host::result();
        if (self.busy || self.query == 4) && seq != self.sequence {
            self.busy = false;
            self.sequence = seq;
            if self.query == 1 {
                self.saved = Text::new(reply.as_str()).unwrap_or_else(|_| Text::empty());
            } else if self.query == 2 {
                self.scan = reply;
            }
            self.message = if reply.as_str().contains("DHCP selected") {
                Text::new("Invalid IP: DHCP selected").unwrap()
            } else if self.query == 7 {
                Text::new(bcm2710_net::cardcheck::status()).unwrap()
            } else if self.query == 2 {
                Text::new("Scan results updated").unwrap()
            } else {
                Text::new(reply.as_str())
                    .unwrap_or_else(|_| Text::new("Response too large").unwrap())
            };
        }
        if self.section == Some(0)
            && self.sub == 3
            && !self.busy
            && self.keyboard.is_none()
            && now >= self.poll_at
        {
            self.poll_at = now + 1000;
            self.send(b"wifi scan results", &[], 2);
        }
        let at = self.l.at(
            p.x as u32,
            p.y as u32,
            self.section.is_none(),
            self.keyboard.is_some(),
        );
        let at = at.filter(|t| self.section != Some(9) || self.sub != 6 || *t == Target::Back);
        if let Some(t) = self.taps.step(p, at, live && !self.busy) {
            if let Target::Key(i) = t {
                let event = self.keyboard.as_mut().map(|(k, _)| k.press(k.key(i)));
                match event {
                    Some(Event::Accept) => self.accept(),
                    Some(Event::Cancel) => {
                        self.keyboard = None;
                    }
                    _ => {}
                }
            } else if t == Target::Back {
                self.armed = None;
                self.user.clear();
                if self.keyboard.take().is_some() {
                } else if self.sub != 0 {
                    self.sub = 0;
                    self.first = 0;
                } else if self.section.take().is_some() {
                    self.first = 0;
                } else {
                    self.done = true;
                }
            } else if let Target::Section(i) = t {
                self.section = Some(i);
                self.first = 0;
                self.sub = 0;
                self.message = Text::empty();
            } else if t == Target::Next {
                self.armed = None;
                let count = self.count();
                if self.first + 5 < count {
                    self.first += 5;
                }
            } else if t == Target::Previous {
                self.armed = None;
                self.first = self.first.saturating_sub(5);
            } else if let Target::Row(i) = t {
                if self.first + i < self.count() {
                    self.activate(self.first + i, now);
                }
            }
        }
        let mut scene = Scene::new();
        self.draw(&mut scene);
        if !self.drawn || scene != self.scene {
            surface.present(&scene, flip);
            self.scene = scene;
            self.drawn = true;
            self.redraws += 1;
        }
    }

    fn count(&self) -> usize {
        match (self.section, self.sub) {
            (Some(0), 1) => 3,
            (Some(0), 2) => self.saved.as_str().split_ascii_whitespace().skip(1).count(),
            (Some(0), 3) => self.scan.as_str().split_ascii_whitespace().skip(2).count(),
            (Some(0), 4) => 3,
            (Some(0), _) => 9,
            (Some(1), _) => 5,
            (Some(2), _) => 1,
            (Some(3), _) => 4,
            (Some(4), _) => if cfg!(feature="picker") {8} else {3},
            (Some(5), _) => 4,
            (Some(6), _) => 5,
            (Some(7), _) => 4,
            (Some(8), _) => 4,
            (Some(9), _) => if cfg!(feature="usb-gps") {6} else {5},
            (Some(10), _) => 1,
            _ => 0,
        }
    }
    fn activate(&mut self, i: usize, now: u64) {
        let s = host::snapshot();
        if self.section == Some(0) && self.sub != 0 {
            match self.sub {
                1 => {
                    self.first = 0;
                    match i {
                        0 => {
                            self.sub = 2;
                            self.send(b"wifi list", &[], 1);
                        }
                        1 => {
                            self.sub = 3;
                            self.send(b"wifi scan", &[], 2);
                        }
                        _ => self.form(Edit::WifiSsid, 32, false),
                    }
                }
                2 => {
                    self.selected = i;
                    self.sub = 4;
                    self.first = 0;
                }
                3 => {
                    if let Some(item) = self.scan.as_str().split_ascii_whitespace().skip(2).nth(i) {
                        let hex = item.split(',').next().unwrap_or("");
                        let mut b = [0; 32];
                        if let Some(n) = unhex(hex, &mut b) {
                            if let Ok(ssid) = core::str::from_utf8(&b[..n]) {
                                if let Ok(t) = Text::new(ssid) {
                                    self.user = t;
                                    self.form(Edit::WifiCountry, 2, false);
                                }
                            }
                        }
                    }
                }
                4 => {
                    let mut line = Line::<256>::new();
                    if i == 0 {
                        if !self.confirmed(30, now) {
                            return;
                        }
                        if let Some(ssid) = self
                            .saved
                            .as_str()
                            .split_ascii_whitespace()
                            .skip(1)
                            .nth(self.selected)
                        {
                            let _ = write!(line, "wifi forget hex:{ssid}");
                        }
                    } else {
                        let to = if i == 1 {
                            self.selected.saturating_sub(1)
                        } else {
                            (self.selected + 1).min(
                                self.saved
                                    .as_str()
                                    .split_ascii_whitespace()
                                    .skip(1)
                                    .count()
                                    .saturating_sub(1),
                            )
                        };
                        let _ = write!(line, "wifi priority {} {to}", self.selected);
                    }
                    self.sub = 1;
                    self.first = 0;
                    self.send(line.bytes(), &[], 0);
                }
                _ => {}
            }
            return;
        }
        // Anything except the second tap on the same destructive row disarms it.
        if !matches!((self.section, i), (Some(4), 1 | 2 | 4) | (Some(5), 1)) {
            self.armed = None;
        }
        match (self.section, i) {
            (Some(0), 0..=2) => {
                if i == 1 {
                    self.send(b"wifi status", &[], 0);
                } else {
                    self.send(b"diagnostics", &[], 0);
                }
            }
            (Some(0), 3) => self.send(
                if s.split {
                    b"net layout single"
                } else {
                    b"net layout split"
                },
                &[],
                0,
            ),
            (Some(0), 4) => self.edit("net hostname ", s.hostname.as_str(), false),
            (Some(0), 5..=7) => {
                let idx = [0, 1, 2][i - 5];
                let mut value = Line::<128>::new();
                if let Some(ip) = s.ip[idx] {
                    let a = ip.address;
                    let g = ip.gateway;
                    let d = ip.dns;
                    let _ = write!(
                        value,
                        "{}.{}.{}.{}/{} {}.{}.{}.{} {}.{}.{}.{}",
                        a[0],
                        a[1],
                        a[2],
                        a[3],
                        ip.prefix,
                        g[0],
                        g[1],
                        g[2],
                        g[3],
                        d[0],
                        d[1],
                        d[2],
                        d[3]
                    );
                } else {
                    let _ = write!(value, "dhcp");
                }
                self.edit(
                    ["net ip builtin ", "net ip wifi ", "net ip usb "][idx],
                    value.str(),
                    false,
                );
            }
            (Some(0), 8) => {
                self.sub = 1;
                self.first = 0;
            }
            (Some(1), 0..=2) => {
                let mut line = Line::<64>::new();
                let _ = write!(
                    line,
                    "audio out {} {}",
                    ["hdmi", "usb", "network"][i],
                    if s.audio[i] { "off" } else { "on" }
                );
                self.send(line.bytes(), &[], 0);
            }
            (Some(1), 3) => {
                let mut n = Line::<4>::new();
                let _ = write!(n, "{}", s.volume);
                self.edit("audio volume ", n.str(), false);
            }
            (Some(1), 4) => self.send(b"audio speakers forget", &[], 0),
            (Some(2), _) => self.form(Edit::LoginUser, 16, false),
            (Some(3), _) => {
                let mut n = Line::<16>::new();
                let _ = write!(
                    n,
                    "{}",
                    [
                        s.brightness as u32,
                        s.sleep_s,
                        s.deck_light as u32,
                        s.deck_turn as u32
                    ][i]
                );
                self.edit(
                    [
                        "display brightness ",
                        "display sleep ",
                        "display deck-light ",
                        "display deck-turn ",
                    ][i],
                    n.str(),
                    false,
                );
            }
            (Some(4), 0) => self.send(b"system status", &[], 0),
            (Some(4), 1) => {
                if self.confirmed(1, now) {
                    self.send(b"system restart", &[], 0);
                }
            }
            (Some(4), 2) => {
                if self.confirmed(2, now) {
                    self.send(b"system reset confirm", &[], 0);
                } else {
                    self.send(b"system reset", &[], 0);
                    self.message = Text::new("Tap Reset again within four seconds").unwrap();
                }
            }
            #[cfg(feature="picker")]
            (Some(4), 3) => self.edit("update url ", s.update_url.as_str(), false),
            #[cfg(feature="picker")]
            (Some(4), 4) => {
                if !s.update_auto && !self.confirmed(8,now) {return;}
                self.send(if s.update_auto {b"update auto off"} else {b"update auto on"},&[],0);
            },
            #[cfg(feature="picker")]
            (Some(4), 5 | 6) => {
                use bcm2710_net::update::client as update;
                if !update::BUSY.load(Ordering::Acquire) && (i==5 || update::status().phase==update::AVAILABLE) {
                    update::JOB.store(if i==5 {1} else {2},Ordering::Release);
                    self.message=Text::empty();
                }
            },
            #[cfg(feature="picker")]
            (Some(4), 7) => {},
            (Some(5), 0) => self.send(b"access status", &[], 0),
            (Some(5), 1) => {
                if self.confirmed(3, now) {
                    self.send(b"access open", &[], 0);
                }
            }
            (Some(5), 2) => self.edit("access token ", "", true),
            (Some(5), 3) => self.edit("access hosts ", "", false),
            (Some(6), _) => self.send(
                [
                    b"startup picker".as_slice(),
                    b"startup last",
                    b"startup ic7300",
                    b"startup ic9700",
                    b"startup ic705",
                ][i],
                &[],
                0,
            ),
            (Some(7), 0) => {
                let mut n = Line::<32>::new();
                let a = s.ntp;
                if a == [0; 4] {
                    let _ = write!(n, "default");
                } else {
                    let _ = write!(n, "{}.{}.{}.{}", a[0], a[1], a[2], a[3]);
                }
                self.edit("clock ntp ", n.str(), false);
            }
            (Some(7), 1) => {
                let mut n = Line::<64>::new();
                let _ = write!(n, "{} {}", s.utc_offset, s.zone.as_str());
                self.edit("clock offset ", n.str(), false);
            }
            (Some(8), _) => {
                let mut prefix = Line::<64>::new();
                let _ = write!(prefix, "rf {} ", input::tiles::RADIOS[i].name);
                let mut value = Line::<256>::new();
                let r = s.rf[i];
                let _ = write!(
                    value,
                    "{}{}{}",
                    ["off", "kiwi", "iq"][r.kind as usize],
                    if r.kind == 0 { "" } else { " " },
                    r.source.as_str()
                );
                self.edit(prefix.str(), value.str(), false);
            }
            (Some(9), 4) => self.send(b"card check", &[], 7),
            (Some(9), 0 | 1) => self.send(b"diagnostics", &[], 0),
            (Some(9), 2) => self.send(b"diagnostics test 8", &[], 4),
            (Some(9), 3) => {
                self.sub = 6;
                self.send(b"system log", &[], 3);
            }
            _ => {}
        }
    }
    fn accept(&mut self) {
        let Some((k, kind)) = self.keyboard.take() else {
            return;
        };
        let value = core::str::from_utf8(k.value()).unwrap_or("");
        match kind {
            Edit::Command(prefix) => {
                let mut line = Line::<512>::new();
                let _ = write!(line, "{}{value}", prefix.as_str());
                self.send(line.bytes(), &[], 0);
                line.b.fill(0);
            }
            Edit::LoginUser => {
                if let Ok(t) = Text::new(value) {
                    self.user = t;
                    self.form(Edit::LoginPassword, 16, true);
                }
            }
            Edit::LoginPassword => {
                let mut line = Line::<64>::new();
                let _ = write!(
                    line,
                    "rsba1 user {} {}",
                    self.user.as_str(),
                    k.value().len()
                );
                self.send(line.bytes(), k.value(), 0);
                self.user.clear();
            }
            Edit::WifiSsid => {
                if let Ok(t) = Text::new(value) {
                    self.user = t;
                    self.form(Edit::WifiCountry, 2, false);
                }
            }
            Edit::WifiCountry => {
                if value.len() == 2 && value.bytes().all(|b| b.is_ascii_uppercase()) {
                    self.country = Text::new(value).unwrap();
                    self.form(Edit::WifiPassword, 63, true);
                } else {
                    self.message = Text::new("Country needs two capitals, e.g. GB").unwrap();
                }
            }
            Edit::WifiPassword => {
                let mut body = [0; 128];
                body[..2].copy_from_slice(self.country.as_str().as_bytes());
                let n = self.user.as_str().len();
                body[2] = n as u8;
                body[3..3 + n].copy_from_slice(self.user.as_str().as_bytes());
                body[3 + n] = k.value().len() as u8;
                body[4 + n..4 + n + k.value().len()].copy_from_slice(k.value());
                let len = 4 + n + k.value().len();
                let mut line = Line::<32>::new();
                let _ = write!(line, "wifi add {len}");
                self.send(line.bytes(), &body[..len], 0);
                body.fill(0);
                self.user.clear();
            }
        }
    }
    fn row(&self, i: usize, s: &Settings) -> Line<256> {
        let mut b = Line::new();
        if self.section == Some(0) && self.sub != 0 {
            match self.sub {
                1 => {
                    let _ = write!(
                        b,
                        "{}",
                        [
                            "Saved networks (priority order)",
                            "Scan networks (tap to add)",
                            "Add Wi-Fi network"
                        ][i]
                    );
                }
                2 => {
                    let hex = self
                        .saved
                        .as_str()
                        .split_ascii_whitespace()
                        .skip(1)
                        .nth(i)
                        .unwrap_or("");
                    let mut ssid = [0; 32];
                    let n = unhex(hex, &mut ssid).unwrap_or(0);
                    let _ = write!(
                        b,
                        "{}: {}",
                        i + 1,
                        core::str::from_utf8(&ssid[..n]).unwrap_or("Binary SSID")
                    );
                }
                3 => {
                    let item = self
                        .scan
                        .as_str()
                        .split_ascii_whitespace()
                        .skip(2)
                        .nth(i)
                        .unwrap_or("");
                    let mut w = item.split(',');
                    let mut ssid = [0; 32];
                    let n = unhex(w.next().unwrap_or(""), &mut ssid).unwrap_or(0);
                    let _ = write!(
                        b,
                        "{}  {} dBm",
                        core::str::from_utf8(&ssid[..n]).unwrap_or("Binary SSID"),
                        w.next().unwrap_or("?")
                    );
                }
                4 => {
                    let _ = write!(
                        b,
                        "{}",
                        [
                            "Forget network (two taps)",
                            "Move up in priority",
                            "Move down in priority"
                        ][i]
                    );
                }
                _ => {}
            }
            return b;
        }
        match (self.section, i) {
            (Some(0), 0..=2) => {
                let addr = match i {
                    0 => bcm2710_net::roles::BUILTIN_ADDR.load(Ordering::Relaxed),
                    1 => {
                        #[cfg(feature = "wifi")]
                        {
                            bcm2710_net::wifi::ADDRESS.load(Ordering::Relaxed)
                        }
                        #[cfg(not(feature = "wifi"))]
                        {
                            0
                        }
                    }
                    _ => bcm2710_net::roles::RADIO_ADDR.load(Ordering::Relaxed),
                }
                .to_be_bytes();
                let _ = write!(
                    b,
                    "{}: {}.{}.{}.{}  {}",
                    ["Built-in", "Wi-Fi", "USB"][i],
                    addr[0],
                    addr[1],
                    addr[2],
                    addr[3],
                    bcm2710_net::roles::policy().role(i).word()
                );
            }
            (Some(0), 3) => {
                let _ = write!(
                    b,
                    "Layout: {} (tap to change)",
                    if s.split { "split" } else { "single" }
                );
            }
            (Some(0), 4) => {
                let _ = write!(
                    b,
                    "Hostname: {} (restart to advertise)",
                    s.hostname.as_str()
                );
            }
            (Some(0), 5..=7) => {
                let _ = write!(
                    b,
                    "{} IP: {}",
                    ["Built-in", "Wi-Fi", "USB"][i - 5],
                    if s.ip[i - 5].is_some() {
                        "fixed (tap to edit)"
                    } else {
                        "DHCP"
                    }
                );
            }
            (Some(0), 8) => {
                let _ = write!(b, "Saved Wi-Fi / scan / add");
            }
            (Some(1), 0..=2) => {
                let _ = write!(
                    b,
                    "{}: {}",
                    ["HDMI", "USB dongle", "Network stream"][i],
                    if s.audio[i] { "on" } else { "off" }
                );
            }
            (Some(1), 3) => {
                let _ = write!(b, "Volume: {}%", s.volume);
            }
            (Some(1), 4) => { let _ = write!(b, "USB speakers: forget"); }
            (Some(2), _) => {
                let _ = write!(b, "Set RS-BA1 user and password (IC-7300)");
            }
            (Some(3), _) => {
                let _ = write!(
                    b,
                    "{}: {}",
                    [
                        "Screen brightness %",
                        "Sleep seconds (0 never)",
                        "Ajazz brightness %",
                        "Ajazz rotation degrees"
                    ][i],
                    [
                        s.brightness as u32,
                        s.sleep_s,
                        s.deck_light as u32,
                        s.deck_turn as u32
                    ][i]
                );
            }
            (Some(4), 0) => {
                let mut tag = [0; 64];
                let n = ctl::TAG.get(&mut tag);
                let _ = write!(
                    b,
                    "{}; card {}; {} MiB free",
                    core::str::from_utf8(&tag[..n]).unwrap_or("?"),
                    if host::CARD_OK.load(Ordering::Relaxed) {
                        "ready"
                    } else {
                        "unavailable"
                    },
                    host::FREE_MIB.load(Ordering::Relaxed)
                );
            }
            (Some(4), 1) => {
                let _ = write!(b, "Restart (two taps)");
            }
            (Some(4), 2) => {
                let _ = write!(b, "Reset saved host settings (two taps)");
            }
            #[cfg(feature="picker")]
            (Some(4), 3) => {let _=write!(b,"Update URL: {}",if s.update_url.as_str().is_empty(){"off"}else{s.update_url.as_str()});},
            #[cfg(feature="picker")]
            (Some(4), 4) => {let _=write!(b,"Install automatically: {}",if s.update_auto{"on"}else{"off (tap required)"});},
            #[cfg(feature="picker")]
            (Some(4), 5) => {let _=write!(b,"Check for update");},
            #[cfg(feature="picker")]
            (Some(4), 6) => {
                use bcm2710_net::update::client as update;
                let _=write!(b,"{}",if update::status().phase==update::AVAILABLE {"Install signed update (tap)"}else{"Install update (check first)"});
            },
            #[cfg(feature="picker")]
            (Some(4), 7) => {
                let u=bcm2710_net::update::client::status();
                let _=write!(b,"{} {}%",u.message.as_str(),u.percent);
            },
            (Some(5), _) => {
                let _ = write!(
                    b,
                    "{}{}",
                    [
                        "Current access: ",
                        "Open access (two taps)",
                        "Set shared token",
                        "Set allowed IPv4 hosts (space separated)"
                    ][i],
                    if i == 0 {
                        ["Open", "Shared token", "Allowed hosts"][s.access as usize]
                    } else {
                        ""
                    }
                );
            }
            (Some(6), _) => {
                let chosen = match i {
                    0 => s.startup == 0,
                    1 => s.startup == 1,
                    _ => s.startup == i as u8,
                };
                let _ = write!(
                    b,
                    "{}{}",
                    if chosen { "* " } else { "" },
                    [
                        "Open picker normally",
                        "Last used radio (5 s, tap cancels)",
                        "IC-7300 (5 s, tap cancels)",
                        "IC-9700 (5 s, tap cancels)",
                        "IC-705 (5 s, tap cancels)"
                    ][i]
                );
            }
            (Some(7), 0) => {
                let _ = write!(
                    b,
                    "NTP server: {}",
                    if s.ntp == [0; 4] {
                        "default (router, then fallback)"
                    } else {
                        "fixed (tap to edit)"
                    }
                );
            }
            (Some(7), 1) => {
                let _ = write!(b, "Display: UTC{:+} min {}", s.utc_offset, s.zone.as_str());
            }
            (Some(7), 2) => {
                if bcm2710_net::sntp::WALL_SETS.load(Ordering::Acquire) > 0 {
                    let utc = (bcm2710_net::access::now_ms() * 1000)
                        .wrapping_add(bcm2710_net::sntp::WALL_OFFSET_US.load(Ordering::Relaxed))
                        as i64
                        / 1_000_000;
                    let civil = bcm2710_net::sntp::Civil::of(cardstore::settings::display_seconds(
                        utc,
                        s.utc_offset,
                    ));
                    let _ = write!(b, "{civil} {}", s.zone.as_str()); #[cfg(feature="usb-gps")] let _=write!(b," ({})",bcm2710_net::gps::source());
                } else {
                    let _ = write!(b, "Waiting for NTP time");
                }
            }
            (Some(7), 3) => {
                let _ = write!(b, "Radios stay UTC, including IC-705 GNSS");
            }
            (Some(8), _) => {
                let r = s.rf[i];
                let _ = write!(
                    b,
                    "{}: {} {}",
                    input::tiles::RADIOS[i].label,
                    ["off", "Kiwi favourite", "I/Q recording"][r.kind as usize],
                    r.source.as_str()
                );
            }
            (Some(9),4)=>{let _=write!(b,"Check card: {}",bcm2710_net::cardcheck::status());} #[cfg(feature="usb-gps")] (Some(9),5)=>{let _=write!(b,"{}",bcm2710_net::gps::status());} (Some(9), 0) => {
                let _ = write!(
                    b,
                    "SoC temperature: {} mC",
                    host::TEMPERATURE.load(Ordering::Relaxed)
                );
            }
            (Some(9), 1) => {
                let _ = write!(
                    b,
                    "Throttling: {:08x}; built-in {} Mb/s",
                    host::THROTTLED.load(Ordering::Relaxed),
                    bcm2710_net::links::LINK_MBPS.load(Ordering::Relaxed)
                );
            }
            (Some(9), 2) => {
                let _ = write!(b, "Network test: 8 gateway pings (GENET)");
            }
            (Some(9), 3) => {
                let _ = write!(b, "Recent log (tap to read)");
            }
            (Some(10), _) => {
                let _ = write!(b, "Transmit: off (this build)");
            }
            _ => {}
        }
        b
    }
    fn draw(&self, d: &mut Scene) {
        if let Some((k, kind)) = &self.keyboard {
            d.fill(
                Rect {
                    x: 0,
                    y: 0,
                    w: self.l.display.0,
                    h: self.l.display.1,
                },
                0x000a1018,
            );
            settings::button(d, self.l.back, b"Cancel", false);
            let label = match kind {
                Edit::Command(p) => p.as_str(),
                Edit::LoginUser => "RS-BA1 user",
                Edit::LoginPassword => "RS-BA1 password",
                Edit::WifiSsid => "Wi-Fi SSID",
                Edit::WifiCountry => "Country (two capitals, e.g. GB)",
                Edit::WifiPassword => "Wi-Fi passphrase (empty for open)",
            };
            d.text(
                Rect {
                    x: 8,
                    y: 8,
                    w: self.l.back.x - 16,
                    h: 56 * self.l.display.1 / 480,
                },
                label.as_bytes(),
            );
            let mut visible = [0; 192];
            let n = k.visible(&mut visible);
            let start = n.saturating_sub(46);
            d.text(
                Rect {
                    x: 8,
                    y: 72 * self.l.display.1 / 480,
                    w: self.l.display.0 - 16,
                    h: 48 * self.l.display.1 / 480,
                },
                &visible[start..n],
            );
            d.text(
                Rect {
                    x: 8,
                    y: 124 * self.l.display.1 / 480,
                    w: self.l.display.0 - 16,
                    h: 32 * self.l.display.1 / 480,
                },
                b"Transmit disabled",
            );
            for i in 0..input::keyboard::KEYS {
                let mut b = [0; 1];
                let label = match k.key(i) {
                    Key::Byte(c) => {
                        b[0] = c;
                        &b[..]
                    }
                    Key::Shift => b"Shift",
                    Key::Symbols => b"#+=",
                    Key::Space => b"_",
                    Key::Backspace => b"Del",
                    Key::Accept => b"Save",
                    Key::Cancel => b"Esc",
                };
                settings::button(
                    d,
                    input::keyboard::rect(self.l.display, i),
                    label,
                    self.taps.held() == Some(Target::Key(i)),
                );
            }
            return;
        }
        if self.section == Some(9) && self.sub == 6 {
            settings::paint(d, &self.l, self.section, &[], None);
            d.fill(
                Rect {
                    x: 8,
                    y: 80 * self.l.display.1 / 480,
                    w: self.l.display.0 - 16,
                    h: 350 * self.l.display.1 / 480,
                },
                0x000a1018,
            );
            d.paragraph(
                Rect { x: 8, y: 80 * self.l.display.1 / 480, w: self.l.display.0 - 16, h: 350 * self.l.display.1 / 480 },
                self.message.as_str().as_bytes(),
            );
            return;
        }
        let s = host::snapshot();
        let rows: [Line<256>; 5] = core::array::from_fn(|i| {
            if self.first + i < self.count() {
                self.row(self.first + i, &s)
            } else {
                Line::new()
            }
        });
        let refs: [&[u8]; 5] = core::array::from_fn(|i| rows[i].bytes());
        settings::paint(d, &self.l, self.section, &refs, self.taps.held());
        if !self.message.as_str().is_empty() {
            let r = Rect {
                x: self.l.previous.x + self.l.previous.w + 8,
                y: self.l.previous.y,
                w: self
                    .l
                    .next
                    .x
                    .saturating_sub(self.l.previous.x + self.l.previous.w + 16),
                h: self.l.previous.h,
            };
            d.text(r, self.message.as_str().as_bytes());
        }
    }
}
fn unhex(s: &str, out: &mut [u8; 32]) -> Option<usize> {
    if s.len() % 2 != 0 || s.len() > 64 {
        return None;
    }
    for (i, b) in s.as_bytes().chunks_exact(2).enumerate() {
        out[i] = u8::from_str_radix(core::str::from_utf8(b).ok()?, 16).ok()?;
    }
    Some(s.len() / 2)
}

#[cfg(test)]
#[path = "settings_page_tests.rs"]
mod tests;
