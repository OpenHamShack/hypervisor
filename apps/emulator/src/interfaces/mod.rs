//! The radio's control interfaces, served to the PC the way the real radio
//! serves them, so wfview, SDR-Control, RS-BA1, WSJT-X through hamlib,
//! flrig and loggers drive the emulator as they would the radio:
//!
//! - CI-V over TCP: the raw CI-V byte stream, framed as the Pi build
//!   serves it on TCP 7300 (hamlib's `-r host:port`, wfview's "network
//!   serial" or any serial-to-TCP bridge).
//! - Icom's LAN server (RS-BA1: control, CI-V and audio on UDP 50001-50003
//!   by default): the IC-705's and IC-9700's own network stacks serve it,
//!   and this module only relays their datagrams to real sockets.
//! - A virtual serial port, which is what the radio's USB CI-V port is to
//!   a PC: a pseudo-terminal on Linux and macOS, one end of a com0com pair
//!   on Windows (no driver ships; README).
//!
//! The emulator is only a transport throughout: every byte a client reads
//! is one the radio's firmware sent, through its own UART or socket.
//! Nothing here answers a command, echoes the USB port (the firmware's
//! "USB Echo Back" does that) or speaks RS-BA1; a radio that ignores a
//! command is seen ignoring it. The IC-7300 has no network on the real
//! radio either, so it has only the serial port.
//!
//! The transports live for as long as the window does, not the run: a
//! program left connected through a Reset carries on with the next boot,
//! and the serial port's path does not change. The worker meets them once
//! per guest slice through `bus::Hub`.
pub mod ask;
pub mod bus;
pub mod serial;
pub mod tcp;
pub mod udp;

use crate::radio::Model;
use eframe::egui;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub use bus::{Hub, Wires};

/// One of a radio's CI-V UARTs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wire {
    /// The USB CI-V port: what a PC's COM port reaches on the real radio.
    Usb,
    /// The [REMOTE] jack (IC-7610): a single-wire CI-V bus.
    Remote,
}

/// What each radio offers, and where each interface goes.
#[derive(Clone, Copy, Debug)]
pub struct Offers {
    pub wires: &'static [Wire],
    /// The wire the CI-V TCP port serves, if the radio has one.
    pub tcp: Option<Wire>,
    pub serial: Wire,
    pub lan: bool,
}

impl Offers {
    pub fn of(model: Model) -> Offers {
        match model {
            // Like the Pi build: TCP and the serial port both reach the one
            // USB CI-V port, through the bus, as two programs on one PC
            // sharing it would.
            Model::Ic705 | Model::Ic9700 => {
                Offers { wires: &[Wire::Usb], tcp: Some(Wire::Usb), serial: Wire::Usb, lan: true }
            }
            // The real 7300 has its USB port and [REMOTE] only, and no LAN.
            Model::Ic7300 => Offers { wires: &[Wire::Usb], tcp: None, serial: Wire::Usb, lan: false },
            // TCP 7300 is [REMOTE] here, as on the Pi (notes/ic7610-serial.md);
            // the serial port is the USB CI-V port, as a PC sees it. The LAN
            // would be Main's own RS-BA1 server, as on the 9700, and the relay
            // for it is built. It is not offered yet: with Network Control
            // on, Main resets the PHY, starts auto-negotiation and never
            // reads it again, so nothing ever answers. A tick box that
            // connects to nothing would look like the user's mistake.
            Model::Ic7610 => Offers {
                wires: &[Wire::Remote, Wire::Usb],
                tcp: Some(Wire::Remote),
                serial: Wire::Usb,
                lan: false,
            },
        }
    }
}

/// One radio's interface settings.
#[derive(Clone, Debug, PartialEq)]
pub struct RadioSettings {
    pub civ_tcp: bool,
    pub civ_port: u16,
    pub lan: bool,
    pub serial: bool,
    /// Windows: the COM port to open (the emulator's end of a com0com pair).
    pub com: String,
}

impl Default for RadioSettings {
    fn default() -> Self {
        RadioSettings {
            civ_tcp: true,
            // The Pi build's port, which is what any existing hamlib or
            // wfview configuration for the Pi already points at.
            civ_port: 7300,
            lan: true,
            // A pty costs nothing until a program opens it; a COM port has
            // to be named first.
            serial: cfg!(unix),
            com: String::new(),
        }
    }
}

/// Every radio's interface settings, kept in the settings file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Settings {
    /// Listen on every network interface. Off, everything binds 127.0.0.1
    /// and only this computer can reach the radio. A CI-V port takes any
    /// command from anyone who can connect, so reaching it from the
    /// network is something to choose, not a default.
    pub network: bool,
    pub radios: [RadioSettings; 4],
}

impl Settings {
    pub fn radio(&self, model: Model) -> &RadioSettings {
        &self.radios[index(model)]
    }
    pub fn radio_mut(&mut self, model: Model) -> &mut RadioSettings {
        &mut self.radios[index(model)]
    }
    pub fn bind_ip(&self) -> std::net::Ipv4Addr {
        if self.network { std::net::Ipv4Addr::UNSPECIFIED } else { std::net::Ipv4Addr::LOCALHOST }
    }
    /// From the settings file's "interfaces" value; anything missing or
    /// malformed keeps its default.
    pub fn from_json(v: &serde_json::Value) -> Settings {
        let mut s = Settings { network: v["network"].as_bool().unwrap_or(false), ..Default::default() };
        for model in Model::ALL {
            let r = &v[model.key()];
            let d = s.radio_mut(model);
            d.civ_tcp = r["civ_tcp"].as_bool().unwrap_or(d.civ_tcp);
            if let Some(p) = r["civ_port"].as_u64().filter(|p| (1..=65535).contains(p)) {
                d.civ_port = p as u16;
            }
            d.lan = r["lan"].as_bool().unwrap_or(d.lan);
            d.serial = r["serial"].as_bool().unwrap_or(d.serial);
            if let Some(c) = r["com"].as_str() {
                d.com = c.into();
            }
        }
        s
    }
    pub fn to_json(&self) -> serde_json::Value {
        let mut v = serde_json::json!({ "network": self.network });
        for model in Model::ALL {
            let r = self.radio(model);
            v[model.key()] = serde_json::json!({
                "civ_tcp": r.civ_tcp, "civ_port": r.civ_port, "lan": r.lan,
                "serial": r.serial, "com": r.com,
            });
        }
        v
    }
}

fn index(model: Model) -> usize {
    Model::ALL.iter().position(|&m| m == model).unwrap()
}

/// What a transport shows in the window. Written by its threads.
#[derive(Default)]
pub struct Status {
    /// Connected programs (TCP clients, LAN peers heard lately).
    pub clients: AtomicUsize,
    /// When a program last sent anything, in ms since the transport
    /// started; 0 for never. A serial port cannot tell whether anything has
    /// it open, so recent traffic is the only connected indicator it has.
    pub heard_ms: AtomicU64,
    /// Chunks of the radio's output a client was too slow to take.
    pub dropped: AtomicU64,
    /// Where to connect: an address, a pty path, a COM name, the ports.
    pub place: Mutex<String>,
    pub error: Mutex<Option<String>>,
    started: Mutex<Option<Instant>>,
}

impl Status {
    fn begin(&self, place: String) {
        *self.started.lock().unwrap() = Some(Instant::now());
        *self.place.lock().unwrap() = place;
    }
    pub fn heard(&self) {
        let started = *self.started.lock().unwrap();
        let ms = started.map_or(1, |t| t.elapsed().as_millis() as u64).max(1);
        self.heard_ms.store(ms, Ordering::Relaxed);
    }
    /// Something has sent to this transport in the last few seconds.
    pub fn in_use(&self) -> bool {
        let heard = self.heard_ms.load(Ordering::Relaxed);
        let started = *self.started.lock().unwrap();
        self.clients.load(Ordering::Relaxed) > 0
            || (heard > 0 && started.is_some_and(|t| t.elapsed().as_millis() as u64 - heard < 5_000))
    }
    fn fail(&self, error: String) {
        *self.error.lock().unwrap() = Some(error);
    }
}

/// A transport's threads, stopped and joined when it is dropped.
pub struct Running {
    pub status: Arc<Status>,
    stop: Arc<AtomicBool>,
    threads: Vec<std::thread::JoinHandle<()>>,
    /// Undone on drop (the serial port's stable symlink).
    cleanup: Option<Box<dyn FnOnce() + Send>>,
}

impl Running {
    fn new(status: Arc<Status>, stop: Arc<AtomicBool>) -> Running {
        Running { status, stop, threads: Vec::new(), cleanup: None }
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
        if let Some(c) = self.cleanup.take() {
            c();
        }
    }
}

/// How long a transport thread waits for input before it looks at its
/// other direction and its stop flag. Short against the 16 ms guest slice
/// the radio's output comes in, long enough to cost nothing idle.
pub(crate) const POLL: Duration = Duration::from_millis(4);

/// The interfaces for the radio the window shows.
pub struct Interfaces {
    model: Model,
    data_dir: PathBuf,
    hub: Arc<Hub>,
    applied: Option<(RadioSettings, bool)>,
    pub tcp: Option<Running>,
    pub serial: Option<Running>,
    pub lan: Option<Running>,
}

impl Interfaces {
    pub fn new(model: Model, data_dir: PathBuf) -> Interfaces {
        Interfaces { model, data_dir, hub: new_hub(model), applied: None, tcp: None, serial: None, lan: None }
    }

    /// The bus a run of `model` meets its clients on (after `apply`).
    pub fn hub(&self) -> Arc<Hub> {
        self.hub.clone()
    }

    /// Bring the transports in line with `settings` for `model`: cheap
    /// when nothing changed, so the window calls it every frame.
    pub fn apply(&mut self, model: Model, settings: &Settings) {
        let want = (settings.radio(model).clone(), settings.network);
        if model == self.model && self.applied.as_ref() == Some(&want) {
            return;
        }
        if model != self.model {
            (self.tcp, self.serial, self.lan) = (None, None, None);
            self.model = model;
            self.hub = new_hub(model);
            self.applied = None;
        }
        let offers = Offers::of(model);
        let (r, ip) = (&want.0, settings.bind_ip());
        // Each transport restarts only when its own settings change, so
        // moving the TCP port does not close the serial port under a
        // program that has it open.
        let old = self.applied.take();
        let changed = |key: fn(&RadioSettings, bool) -> (bool, u16, String)| {
            old.as_ref().map(|(r, n)| key(r, *n)) != Some(key(&want.0, want.1))
        };
        if changed(|r, n| (r.civ_tcp, r.civ_port, n.to_string())) {
            self.tcp = None;
            if let (Some(wire), true) = (offers.tcp, r.civ_tcp) {
                self.tcp = Some(tcp::serve(&self.hub, wire, (ip, r.civ_port).into()));
            }
        }
        if changed(|r, _| (r.serial, 0, r.com.clone())) {
            self.serial = None;
            if r.serial {
                let link = link_path(&self.data_dir, model);
                self.serial = Some(serial::serve(&self.hub, offers.serial, &link, &r.com));
            }
        }
        if changed(|r, n| (r.lan, 0, n.to_string())) {
            self.lan = None;
            if let (Some(rings), true) = (&self.hub.net, offers.lan && r.lan) {
                self.lan = Some(udp::serve(rings.clone(), ip));
            }
            self.hub.set_net_up(offers.lan && r.lan);
        }
        self.applied = Some(want);
    }

    /// The window's Interfaces section; true if `settings` changed.
    pub fn ui(&self, ui: &mut egui::Ui, model: Model, settings: &mut Settings) -> bool {
        let offers = Offers::of(model);
        let before = settings.clone();
        let r = settings.radio_mut(model);
        let row = |ui: &mut egui::Ui, running: &Option<Running>| {
            if let Some(t) = running {
                let place = t.status.place.lock().unwrap().clone();
                if let Some(e) = t.status.error.lock().unwrap().clone() {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                } else {
                    let (dot, tip) = if t.status.in_use() { ("●", "in use") } else { ("○", "no client") };
                    ui.label(dot).on_hover_text(tip);
                    ui.monospace(place);
                    let n = t.status.clients.load(Ordering::Relaxed);
                    if n > 1 {
                        ui.label(format!("{n} clients"));
                    }
                }
            }
        };
        if offers.tcp.is_some() {
            ui.horizontal(|ui| {
                ui.checkbox(&mut r.civ_tcp, "CI-V over TCP, port");
                ui.add(egui::DragValue::new(&mut r.civ_port).range(1..=65535));
                row(ui, &self.tcp);
            });
        }
        ui.horizontal(|ui| {
            let label = if cfg!(windows) { "Serial port (COM)" } else { "Serial port (pty)" };
            ui.checkbox(&mut r.serial, label).on_hover_text(
                "The radio's USB CI-V port, as a PC sees it. On Windows, the emulator's end of a com0com pair; \
                 programs open the other end.",
            );
            if cfg!(windows) {
                ui.add(egui::TextEdit::singleline(&mut r.com).hint_text("COM10").desired_width(70.0));
            }
            row(ui, &self.serial);
        });
        if offers.lan {
            ui.horizontal(|ui| {
                ui.checkbox(&mut r.lan, "LAN (RS-BA1)").on_hover_text(
                    "The radio's own network server, with the ports set in its Network menu (50001-50003 \
                     by default). Turn on Network Control and add a user there, as on the real radio.",
                );
                row(ui, &self.lan);
            });
        }
        ui.checkbox(&mut settings.network, "Listen on the network, not just this computer")
            .on_hover_text("Anyone who can reach this computer could then control the radio.");
        *settings != before
    }
}

fn new_hub(model: Model) -> Arc<Hub> {
    let offers = Offers::of(model);
    let hub = Hub::new(offers.wires, offers.lan.then(|| Arc::new(udp::Rings::new())));
    Arc::new(hub.with_civ(model.civ()))
}

/// The serial port's stable name, `<data folder>/<radio>-civ`, in the
/// folder the firmware and settings already live in.
pub fn link_path(data_dir: &Path, model: Model) -> PathBuf {
    data_dir.join(format!("{}-civ", model.key()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_round_trip_and_bad_values_keep_defaults() {
        let mut s = Settings::default();
        s.network = true;
        s.radio_mut(Model::Ic9700).civ_port = 4532;
        s.radio_mut(Model::Ic7300).serial = false;
        s.radio_mut(Model::Ic7610).com = "COM12".into();
        assert_eq!(Settings::from_json(&s.to_json()), s);
        let v = serde_json::json!({ "ic705": { "civ_port": 0, "lan": "yes" } });
        let d = Settings::from_json(&v);
        assert_eq!(d, Settings::default());
        assert_eq!(d.bind_ip(), std::net::Ipv4Addr::LOCALHOST, "this computer only by default");
        assert_eq!(d.radio(Model::Ic705).civ_port, 7300);
    }
}

/// Each radio's real firmware answering a CI-V frequency read on every
/// wire the app serves, through the same bus and worker the window uses:
/// the read goes in at the bus, the answer comes back from the firmware's
/// UART, and nothing in between makes one up.
///
/// Ignored: they need Icom's update for each radio. Run one radio at a
/// time, from a settings folder of its own (the update is imported there
/// and the radio started from a blank EEPROM, as a new one is):
///
///   XDG_CONFIG_HOME=~/build/x/ic7300 ICOM7300_UPDATE=.../7300_143.zip \
///     cargo test -p emulator --release --lib interfaces::firmware::ic7300 -- --ignored
///
/// (ICOM705_UPDATE, ICOM9700_UPDATE and ICOM7610_UPDATE for the others.)
/// tools/emu_interfaces_check.py does the same with hamlib's rigctl on
/// the real transports.
#[cfg(test)]
pub(crate) mod firmware {
    use super::*;
    use crate::pace::Speed;
    use crate::worker::{self, Input, Shared};
    use std::sync::mpsc::RecvTimeoutError;

    fn read_frequency(model: Model, update_var: &str, address: u8) {
        let update = PathBuf::from(std::env::var_os(update_var).unwrap_or_else(|| panic!("{update_var} names the radio's update")));
        let config = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).expect("XDG_CONFIG_HOME: a settings folder for this test alone");
        assert!(std::env::var_os("HOME").is_none_or(|h| PathBuf::from(h).join(".config") != config), "not the user's own settings");
        let _ = std::fs::remove_file(crate::firmware::data_dir().join("eeprom").join(format!("{}.img", model.key())));

        let hub = new_hub(model);
        let links: Vec<(Wire, bus::Link)> = Offers::of(model)
            .wires
            .iter()
            .map(|&w| (w, hub.attach(w, w == Wire::Remote, Arc::new(Status::default())).unwrap()))
            .collect();
        let shared = Arc::new(Shared::default());
        *shared.hub.lock().unwrap() = Some(hub);
        shared.running.store(true, Ordering::Relaxed);
        let (input, rx) = std::sync::mpsc::channel();
        // A new 7300, 9700 or 7610 comes up switched off: hold POWER.
        if model != Model::Ic705 {
            let id = crate::cli::press_key(model.tables(), "POWER").unwrap();
            input.send(Input::KeyAt { id, down: true, at_ns: 5_000_000_000 }).unwrap();
            input.send(Input::KeyAt { id, down: false, at_ns: 6_500_000_000 }).unwrap();
        }
        let seen = shared.clone();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                worker::run(model, update, Speed::Fastest, rx, seen, || {}, |_| -> Result<(), String> {
                    panic!("a muted test never opens an audio device")
                })
            })
            .unwrap();

        let read = [0xfe, 0xfe, address, 0xe0, 0x03, 0xfd];
        for (wire, link) in &links {
            let wall = Instant::now();
            let mut heard = Vec::new();
            let answer = loop {
                if let Some(e) = shared.error.lock().unwrap().as_ref() {
                    panic!("the radio stopped: {e}");
                }
                assert!(wall.elapsed() < Duration::from_secs(600), "{wire:?}: no answer; heard {heard:02x?}");
                link.to_radio.send(read.to_vec()).unwrap();
                let until = Instant::now() + Duration::from_secs(2);
                while let Some(left) = until.checked_duration_since(Instant::now()) {
                    match link.from_radio.recv_timeout(left) {
                        Ok(chunk) => heard.extend(chunk),
                        Err(RecvTimeoutError::Timeout) => break,
                        Err(RecvTimeoutError::Disconnected) => panic!("bus gone"),
                    }
                }
                let reply = [0xfe, 0xfe, 0xe0, address, 0x03];
                if let Some(at) = heard.windows(5).position(|w| w == reply) {
                    break heard[at..].iter().take_while(|&&b| b != 0xfd).copied().collect::<Vec<_>>();
                }
                heard.clear();
            };
            // Five BCD bytes, least significant first: a frequency the radio
            // can be on, not just any bytes after the command.
            assert_eq!(answer.len(), 10, "{wire:?}: {answer:02x?}");
            let hz = answer[5..].iter().rev().fold(0u64, |n, &b| n * 100 + u64::from(b >> 4) * 10 + u64::from(b & 15));
            eprintln!("{} {wire:?}: {hz} Hz at guest {:.1} s", model.label(), shared.guest_ns.load(Ordering::Relaxed) as f64 / 1e9);
            assert!((30_000..=1_300_000_000).contains(&hz), "{hz}");
        }
        input.send(Input::Stop).unwrap();
        worker.join().unwrap();
    }

    #[test]
    #[ignore = "requires ICOM705_UPDATE and XDG_CONFIG_HOME"]
    fn ic705() {
        read_frequency(Model::Ic705, "ICOM705_UPDATE", 0xa4);
    }
    #[test]
    #[ignore = "requires ICOM7300_UPDATE and XDG_CONFIG_HOME"]
    fn ic7300() {
        read_frequency(Model::Ic7300, "ICOM7300_UPDATE", 0x94);
    }
    #[test]
    #[ignore = "requires ICOM9700_UPDATE and XDG_CONFIG_HOME"]
    fn ic9700() {
        read_frequency(Model::Ic9700, "ICOM9700_UPDATE", 0xa2);
    }
    /// [REMOTE] and the USB port, each with the firmware's own answer.
    #[test]
    #[ignore = "requires ICOM7610_UPDATE and XDG_CONFIG_HOME"]
    fn ic7610() {
        read_frequency(Model::Ic7610, "ICOM7610_UPDATE", 0x98);
    }

    /// The firmware's answer to `body` that starts FE FE E0 <address>
    /// <answer...>, without the FD, asked again every 2 s until one comes
    /// or `secs` pass.
    pub(crate) fn ask(link: &bus::Link, shared: &Shared, address: u8, body: &[u8], answer: &[u8], secs: u64) -> Vec<u8> {
        let frame = [&[0xfe, 0xfe, address, 0xe0][..], body, &[0xfd]].concat();
        let reply = [&[0xfe, 0xfe, 0xe0, address][..], answer].concat();
        let wall = Instant::now();
        let mut heard = Vec::new();
        loop {
            if let Some(e) = shared.error.lock().unwrap().as_ref() {
                panic!("the radio stopped: {e}");
            }
            assert!(wall.elapsed() < Duration::from_secs(secs), "no answer to {body:02x?}; heard {heard:02x?}");
            link.to_radio.send(frame.clone()).unwrap();
            let until = Instant::now() + Duration::from_secs(2);
            while let Some(left) = until.checked_duration_since(Instant::now()) {
                match link.from_radio.recv_timeout(left) {
                    Ok(chunk) => heard.extend(chunk),
                    Err(RecvTimeoutError::Timeout) => break,
                    Err(RecvTimeoutError::Disconnected) => panic!("bus gone"),
                }
            }
            if let Some(at) = heard.windows(reply.len()).position(|w| w == reply) {
                return heard[at..].iter().take_while(|&&b| b != 0xfd).copied().collect();
            }
            heard.clear();
        }
    }

    pub(crate) fn bcd(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0, |n, &b| n * 100 + u64::from(b >> 4) * 10 + u64::from(b & 15))
    }

    /// TWIN PBT turned clockwise on the panel raises both CI-V values
    /// (14 07 inner, 14 08 outer: 0000 is fully counter-clockwise, 0255
    /// fully clockwise, as Icom's CI-V reference gives every knob), and
    /// the main dial and RIT, turned the same way, raise the frequency and
    /// the RIT offset, so a sign flipped for every encoder cannot pass as
    /// a correct PBT. Every value is the firmware's own answer over
    /// [REMOTE].
    #[test]
    #[ignore = "requires ICOM7610_UPDATE and XDG_CONFIG_HOME"]
    fn ic7610_twin_pbt_turns_the_way_the_panel_says() {
        let model = Model::Ic7610;
        let update = PathBuf::from(std::env::var_os("ICOM7610_UPDATE").expect("ICOM7610_UPDATE names the update"));
        let config = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).expect("XDG_CONFIG_HOME: a settings folder for this test alone");
        assert!(std::env::var_os("HOME").is_none_or(|h| PathBuf::from(h).join(".config") != config), "not the user's own settings");
        let _ = std::fs::remove_file(crate::firmware::data_dir().join("eeprom").join(format!("{}.img", model.key())));
        let hub = new_hub(model);
        let link = hub.attach(Wire::Remote, true, Arc::new(Status::default())).unwrap();
        let shared = Arc::new(Shared::default());
        *shared.hub.lock().unwrap() = Some(hub);
        shared.running.store(true, Ordering::Relaxed);
        let (input, rx) = std::sync::mpsc::channel();
        let id = crate::cli::press_key(model.tables(), "POWER").unwrap();
        input.send(Input::KeyAt { id, down: true, at_ns: 5_000_000_000 }).unwrap();
        input.send(Input::KeyAt { id, down: false, at_ns: 6_500_000_000 }).unwrap();
        let seen = shared.clone();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                worker::run(model, update, Speed::Fastest, rx, seen, || {}, |_| -> Result<(), String> {
                    panic!("a muted test never opens an audio device")
                })
            })
            .unwrap();
        let encoder = |name: &str| model.tables().encoders.iter().position(|&e| e == name).unwrap();
        let read = |body: &[u8]| {
            let a = ask(&link, &shared, 0x98, body, body, 600);
            bcd(&a[4 + body.len()..])
        };
        // The frequency and RIT offset are BCD least significant byte first;
        // the RIT offset ends with its sign (01 = minus).
        let hz = || {
            let a = ask(&link, &shared, 0x98, &[0x03], &[0x03], 600);
            a[5..].iter().rev().fold(0u64, |n, &b| n * 100 + u64::from(b >> 4) * 10 + u64::from(b & 15))
        };
        let rit = || {
            let a = ask(&link, &shared, 0x98, &[0x21, 0x00], &[0x21, 0x00], 600);
            let n = a[6..8].iter().rev().fold(0i64, |n, &b| n * 100 + i64::from(b >> 4) * 10 + i64::from(b & 15));
            if a[8] == 1 { -n } else { n }
        };
        // RIT on, so its knob moves the offset.
        ask(&link, &shared, 0x98, &[0x21, 0x01, 0x01], &[0xfb], 600);
        let (f0, inner0, outer0, rit0) = (hz(), read(&[0x14, 0x07]), read(&[0x14, 0x08]), rit());
        for name in ["MAIN_DIAL", "PBT_IN", "PBT_OUT", "RIT_DELTA_TX"] {
            input.send(Input::Turn(encoder(name), 8)).unwrap();
        }
        std::thread::sleep(Duration::from_secs(3));
        let (f1, inner1, outer1, rit1) = (hz(), read(&[0x14, 0x07]), read(&[0x14, 0x08]), rit());
        eprintln!("dial {f0} -> {f1} Hz; PBT inner {inner0} -> {inner1}, outer {outer0} -> {outer1}; RIT {rit0} -> {rit1} Hz");
        input.send(Input::Stop).unwrap();
        worker.join().unwrap();
        assert!(f1 > f0, "the dial turned clockwise went down: {f0} -> {f1}");
        assert!(rit1 > rit0, "RIT turned clockwise: {rit0} -> {rit1}");
        assert!(inner1 > inner0, "PBT inner turned clockwise: {inner0} -> {inner1}");
        assert!(outer1 > outer0, "PBT outer turned clockwise: {outer0} -> {outer1}");
    }
}
