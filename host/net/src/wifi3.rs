//! The Pi's Wi-Fi on core 3 (the `wifi` feature): the CYW43456 (Pi 400)
//! or CYW43455 (Pi 4) on the
//! EMMC controller's SDIO bus (bcm2711::emmc), driven by host/cyw43 as
//! the sibling kernel's kernel/src/wifi.rs drives it, as a second smoltcp
//! interface beside GENET's (genet3.rs, which owns the loop and pairs the
//! two interfaces' services). notes/wifi.md has the whole design.
//!
//! **What runs when.** Everything is polled from genet3.rs's loop, like
//! the rest of core 3:
//!
//! - the chip's power line (WL_ON, the firmware's GPIO expander) is pulsed
//!   low for 100 ms and given 250 ms for the chip's ROM, as phases of the
//!   loop rather than waits, so Ethernet runs meanwhile;
//! - the bring-up proper (SDIO enumeration, the 400 KB firmware download,
//!   the CLM blob, the station's ioctls, and the WPA2 key derivation) is
//!   one blocking call, a few hundred milliseconds once at the start. GENET
//!   keeps receiving into its 256 buffers meanwhile and TCP covers the
//!   pause; the radio, on core 0, never notices. Splitting the driver's
//!   bring-up into steps would fork it from the sibling kernel's;
//! - after that the station is polled every millisecond (each poll reads
//!   the chip's interrupt status over SDIO, about 10 us), at once again
//!   while frames are arriving.
//!
//! **Failures** print one line and are retried, never fatal: a bring-up
//! that fails is tried again after 30 s, a station that fails while up
//! (an SDIO error, the firmware halting) is dropped and brought up again
//! after 10 s, as the sibling kernel does. Ethernet is never affected.

use super::*;
use crate::wifi::{self as given, Given};
use bcm2711::emmc::{self, Emmc};
use cyw43::chip::Chip;
use cyw43::protocol::Protocol;
use cyw43::station::{State, Station};
use crate::wifi_config::{Config as Networks, Profile};
use crate::wifi_manager::{Action, Control, Policy};

// Only core 3 accesses this service, sequentially between driver polls and
// control socket steps. No other core receives a credential reference.
static mut CONTROL: Option<Control> = None;
fn control() -> Option<&'static mut Control> {
    unsafe { (&mut *(&raw mut CONTROL)).as_mut() }
}
pub(super) fn command(cmd: ctl::WifiCmd<'_>, body: &[u8]) -> alloc::string::String {
    match control() {
        Some(c) => c.execute(cmd, body, |cfg| card().and_then(|d| radios::wifi_save(d, cfg))),
        None => alloc::string::String::from("err Wi-Fi is unavailable\n"),
    }
}

/// The EMMC controller as the driver's SDIO host.
pub(super) struct Sd(Emmc);

impl cyw43::sdio::Host for Sd {
    fn command(&mut self, index: u8, arg: u32, response: cyw43::sdio::Response, data: Option<(cyw43::sdio::Data<'_>, usize)>) -> Result<u32, &'static str> {
        use cyw43::sdio::{Data as D, Response as R};
        // R4 is framed as R3 (no CRC, no index); R5 and R6 as R1.
        let resp = match response {
            R::None => emmc::Resp::None,
            R::R4 => emmc::Resp::R3,
            R::R5 | R::R6 => emmc::Resp::R1,
            R::R1b => emmc::Resp::R1b,
        };
        let data = data.map(|(d, n)| {
            (
                match d {
                    D::Read(b) => emmc::Data::Read(b),
                    D::Write(b) => emmc::Data::Write(b),
                },
                n,
            )
        });
        self.0.command(index as u32, arg, resp, data)
    }
    fn clock(&mut self, hz: u32) {
        self.0.set_clock(hz);
    }
    fn wide(&mut self) {
        self.0.set_wide();
    }
    fn now_ms(&self) -> u64 {
        micros() / 1000
    }
    fn delay_ms(&mut self, ms: u32) {
        bcm2711::delay_us(ms as u64 * 1000);
    }
}

type Sta = Station<Sd>;

#[derive(Clone, Copy)]
enum Phase {
    /// WL_ON set low at the time given.
    Low(u64),
    /// WL_ON set high at the time given; bring-up once the ROM has had 250 ms.
    High(u64),
    Up,
    /// Start again at the time given.
    Retry(u64),
}

const RETRY_BRINGUP_US: u64 = 30_000_000;
const RETRY_FAILED_US: u64 = 10_000_000;
const POLL_US: u64 = 1_000;

pub(super) struct Wifi {
    given: Given,
    phase: Phase,
    pub(super) station: Option<Sta>,
    old: State,
    config: Networks,
    policy: Policy,
    revision: u32,
    change_at: Option<u64>,
    next_rssi: u64,
    pub(super) generation: u32,
    next_poll: u64,
    /// A transmit the driver refused (an SDIO error): acted on at the next
    /// step, as a poll's error is.
    error: Option<&'static str>,
    reported_drops: u32,
    /// The station's MAC, once it has been up.
    pub(super) mac: Option<[u8; 6]>,
    pub(super) frames_in: u32,
    pub(super) frames_out: u32, #[cfg(feature = "wifi-radio")] pub(super) radio: crate::wifi_radio::Controller, #[cfg(feature = "wifi-radio")] ap: cyw43::ap::AccessPoint, #[cfg(feature = "wifi-radio")] scan_active: bool,
}

impl Wifi {
    /// None (and one line) if the image carries no Wi-Fi records.
    pub(super) fn new(now: u64) -> Option<Wifi> {
        let g = given::given();
        if let Some(why) = g.missing() {
            print_line(format_args!("wifi: off: the image has {why}; tools/wifi_stage.sh, then make image with wifi"));
            return None;
        }
        let mut config = match card().and_then(radios::wifi_load) {
            Ok(Some(c)) => c,
            Ok(None) => Networks::new(g.ap_key).unwrap(),
            Err(_) => {
                print_line(format_args!("wifi: card settings unavailable; image default and recovery AP available"));
                Networks::new(g.ap_key).unwrap()
            }
        };
        if let Some(n) = g.network {
            if let Ok(p) = Profile::new(n.country, n.ssid, n.passphrase) { config.builtin(p); }
        }
        unsafe { CONTROL = Some(Control::new(config.clone(), g.network.map(|n| n.ssid.to_vec()))) };
        Some(Wifi {
            given: g,
            phase: Phase::Retry(now),
            station: None,
            old: State::Idle,
            config,
            policy: Policy::new(now / 1000),
            revision: 0,
            change_at: None,
            next_rssi: 0,
            generation: 0,
            next_poll: 0,
            error: None,
            reported_drops: 0,
            mac: None,
            frames_in: 0,
            frames_out: 0, #[cfg(feature = "wifi-radio")] radio: crate::wifi_radio::Controller::new(), #[cfg(feature = "wifi-radio")] ap: cyw43::ap::AccessPoint::new(), #[cfg(feature = "wifi-radio")] scan_active: false,
        })
    }

    pub(super) fn linked(&self) -> bool {
        #[cfg(feature = "wifi-radio")] { return radio::usable(self); } #[cfg(not(feature = "wifi-radio"))] self.station.as_ref().is_some_and(|s| s.ap || s.state == State::Linked)
    }

    pub(super) fn ap(&self) -> bool { self.station.as_ref().is_some_and(|s| s.ap) }

    /// Transport only during card I/O. Configuration changes and reconnect
    /// policy run on the next outer loop, outside any settings transaction.
    pub(super) fn transport(&mut self, now: u64) {
        if now < self.next_poll {return;}
        self.next_poll=now+POLL_US;
        if let Some(s)=self.station.as_mut() {
            if let Err(e)=s.poll() {self.error=Some(e);}
        }
    }

    /// The loop's call: power, bring-up, polling, and the log.
    pub(super) fn step(&mut self, now: u64) {
        match self.phase {
            Phase::Retry(at) if now >= at => {
                wl_on(false);
                self.phase = Phase::Low(now);
            }
            Phase::Low(at) if now >= at + 100_000 => {
                wl_on(true);
                self.phase = Phase::High(now);
            }
            Phase::High(at) if now >= at + 250_000 => {
                let t0 = micros();
                match bring_up(&self.given) {
                    Ok(s) => {
                        let (used, peak) = crate::heap::usage();
                        print_line(format_args!(
                            "wifi: up in {} ms (core 3 held for that long; GENET buffered); heap {} KB in use, {} KB at most",
                            (micros() - t0) / 1000,
                            used / 1024,
                            peak / 1024
                        ));
                        self.mac = Some(s.mac);
                        self.station = Some(s);
                        self.old = State::Idle;
                        self.phase = Phase::Up;
                        self.policy = Policy::new(micros() / 1000);
                        #[cfg(feature = "wifi-radio")]
                        { self.radio = crate::wifi_radio::Controller::new(); self.ap = cyw43::ap::AccessPoint::new(); }
                        self.generation = self.generation.wrapping_add(1);
                    }
                    Err(e) => {
                        print_line(format_args!("wifi: bring-up failed: {e}; again in 30 s, Ethernet unaffected"));
                        self.phase = Phase::Retry(micros() + RETRY_BRINGUP_US);
                    }
                }
            }
            Phase::Up => {
                if let Some(e) = self.error.take() {
                    self.fail(e, now);
                } else if { #[cfg(feature = "wifi-radio")] { !self.radio_step(now) && now >= self.next_poll } #[cfg(not(feature = "wifi-radio"))] { now >= self.next_poll } } {
                    self.poll(now);
                }
            }
            _ => {}
        }
    }

    fn manage(&mut self, now: u64) -> Result<(), &'static str> {
        #[cfg(feature = "wifi-radio")]
        if self.radio_requested() { return Ok(()); }
        let Some(c) = control() else { return Ok(()) };
        let Some(s) = self.station.as_mut() else { return Ok(()) };
        if self.revision != c.revision {
            let at = *self.change_at.get_or_insert(now + 500_000);
            if now >= at {
                let keep = s.current_ssid().and_then(|ssid| self.config.networks.iter().find(|p| p.credential.ssid == ssid))
                    .is_some_and(|old| c.config.networks.iter().any(|p| p.country == old.country && p.credential.ssid == old.credential.ssid && p.credential.pmk == old.credential.pmk));
                if !keep && !matches!(s.state, State::Idle) { s.disconnect()?; }
                if s.ap && self.config.ap_key != c.config.ap_key { s.stop_ap()?; s.start_ap(&c.config.ap_key)?; self.generation = self.generation.wrapping_add(1); }
                self.config = c.config.clone();
                self.revision = c.revision;
                self.change_at = None;
                self.policy.changed(now / 1000);
                c.scan_requested = true;
            }
        }
        if c.scan_requested && !s.scanning && s.state != State::Joining {
            s.scan()?;
            c.scan_requested = false;
        }
        if let Some(action) = self.policy.step(now / 1000, s.state, s.scanning, &self.config, &s.networks) {
            match action {
                Action::Scan => { s.scan()?; },
                Action::Join(i) => {
                    let p = &self.config.networks[i];
                    s.country(p.country)?;
                    // A stale failure is consumed by this choice; the driver
                    // remains callable directly for a future 705 WLAN owner.
                    s.join(p.credential.clone())?;
                    if !s.ap { self.generation = self.generation.wrapping_add(1); }
                }
                Action::StartAp => {
                    s.start_ap(&self.config.ap_key)?;
                    self.generation = self.generation.wrapping_add(1);
                }
                Action::StopAp => {
                    s.stop_ap()?;
                    self.generation = self.generation.wrapping_add(1);
                }
            }
            if let Some(line) = crate::wifi_manager::action_log(action) { print_line(format_args!("{line}")); }
        }
        self.mac = Some(if s.ap { cyw43::ap::mac(s.mac) } else { s.mac });
        c.status.mode = if s.ap { "ap" } else { match s.state { State::Linked => "station", State::Joining => "joining", _ => "searching" } };
        c.status.ssid = if s.ap { cyw43::ap::name(s.mac).into_bytes() } else { s.current_ssid().unwrap_or(&[]).to_vec() };
        c.status.scanning = s.scanning;
        c.status.address = given::ADDRESS.load(Ordering::Relaxed).to_be_bytes();
        given::LINKED.store(s.ap || s.state == State::Linked, Ordering::Relaxed);
        if s.state == State::Linked && !s.ap {
            if now >= self.next_rssi { c.status.rssi = s.rssi().ok(); self.next_rssi = now + 5_000_000; }
        } else { c.status.rssi = None; }
        Ok(())
    }

    fn poll(&mut self, now: u64) {
        let Some(s) = self.station.as_mut() else { return };
        let was_scanning = s.scanning;
        if let Err(e) = s.poll() {
            return self.fail(e, now);
        }
        if was_scanning && !s.scanning {
            self.policy.scanned();
            if let Some(c) = control() { c.heard = s.networks.clone(); }
        }
        // Again at once while frames are arriving (the driver reads at most
        // 16 a poll), else in a millisecond.
        self.next_poll = if s.protocol.frames_read != self.frames_in { now } else { now + POLL_US };
        self.frames_in = s.protocol.frames_read;
        if s.state != self.old {
            let quiet = matches!((self.old, s.state), (State::Failed, State::Joining) | (State::Joining, State::Failed)) && s.missing();
            self.old = s.state;
            if !quiet {
                print_line(format_args!("wifi: {:?} (reason {})", s.state, s.last_reason));
                if matches!(s.state, State::Failed | State::Lost) {
                    print_line(format_args!("wifi: recent events (kind, status, reason, flags, ms): {:?}", s.recent));
                }
            }
            if s.state == State::Linked {
                let (used, peak) = crate::heap::usage();
                print_line(format_args!("wifi: heap {} KB in use, {} KB at most", used / 1024, peak / 1024));
                match s.link_info() {
                    Ok((b, ch)) => print_line(format_args!(
                        "wifi: linked to {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} on channel {ch}",
                        b[0], b[1], b[2], b[3], b[4], b[5]
                    )),
                    Err(e) => print_line(format_args!("wifi: linked; BSSID/channel unknown ({e})")),
                }
            }
            given::LINKED.store(s.state == State::Linked, Ordering::Relaxed);
        }
        for n in s.notes.drain(..) {
            print_line(format_args!("wifi: {n}"));
        }
        if s.protocol.dropped != self.reported_drops {
            if self.reported_drops < 5 {
                print_line(format_args!(
                    "wifi: {} received frames dropped (queue full or unusable; last unusable length {})",
                    s.protocol.dropped, s.protocol.last_bad_len
                ));
            }
            self.reported_drops = s.protocol.dropped;
        }
        if let Err(e) = self.manage(now) { self.fail(e, now); }
    }

    fn fail(&mut self, e: &'static str, now: u64) {
        if let Some(s) = &self.station {
            let p = &s.protocol;
            print_line(format_args!(
                "wifi: {e} (after ioctl {} ({}), firmware error {}, {} frames read); the radio again in 10 s",
                p.last_ioctl, p.last_var, p.last_error, p.frames_read
            ));
        } else {
            print_line(format_args!("wifi: {e}; again in 10 s"));
        }
        self.station = None;
        if let Some(c) = control() { c.status.mode = "retrying"; c.status.address = [0;4]; c.status.rssi = None; c.status.ssid.clear(); c.status.scanning = false; }
        given::LINKED.store(false, Ordering::Relaxed);
        self.phase = Phase::Retry(now + RETRY_FAILED_US);
    }

    /// Before a reset: leave the network, so the access point is not left
    /// holding an association (the sibling kernel found the first join after a
    /// restart without one usually failed), and give the firmware 50 ms
    /// to send the frame.
    pub(super) fn leave(&mut self) {
        #[cfg(feature = "wifi-radio")] { let _ = crate::wifi_radio::Driver::stop(self); }
        if let Some(s) = self.station.as_mut() {
            let _ = s.stop_ap();
            let _ = s.disconnect();
            bcm2711::delay_us(50_000);
        }
    }
}

/// WL_ON through the firmware's GPIO expander (bcm2711::emmc::wl_on).
fn wl_on(on: bool) {
    if !emmc::wl_on(on) {
        print_line(format_args!("wifi: WL_ON did not read back {}", if on { "high" } else { "low" }));
    }
}

/// The sibling kernel's Pi 400 bring_up (kernel/src/wifi.rs), with the image's
/// records in place of its card's files: the chip, its firmware, the CLM
/// blob, the station, and the host supplicant's seed.
fn bring_up(g: &Given) -> Result<Sta, &'static str> {
    let host = Sd(Emmc::wifi()?);
    let base = host.0.base_clock();
    let mut chip = Chip::probe(host)?;
    print_line(format_args!(
        "wifi: chip {:#x} rev {}, {} cores, {} KiB RAM at {:#x}, functions found enabled {:#x}; EMMC clock {} Hz",
        chip.id, chip.revision, chip.cores.len(), chip.ram_size / 1024, chip.ram_base, chip.bus.stale_functions, base
    ));
    // The chip picks the set: one image carries the Pi 400's CYW43456
    // and the Pi 4's CYW43455 (wifi.rs), and nothing else differs between
    // their bring-ups.
    let set = match chip.firmware()? {
        cyw43::chip::Firmware::Cyw43456 => g.set(given::Kind::Cyw43456)?,
        cyw43::chip::Firmware::Cyw43455 => g.set(given::Kind::Cyw43455)?,
        _ => return Err("wifi: not a CYW43455/43456, which are all this image has firmware for"),
    };
    if let Err(e) = chip.boot(set.firmware, set.nvram) {
        print_line(format_args!("wifi: boot failed: last word {:#x}", chip.boot_seen[1]));
        return Err(e);
    }
    print_line(format_args!("wifi: firmware booted in {} ms, shared {:#x}, F2 ready", chip.boot_ms, chip.shared));
    let mut protocol = Protocol::new(chip);
    if let Err(e) = protocol.clm(set.clm) {
        print_line(format_args!("wifi: {e}: ioctl {} ({}), firmware error {}", protocol.last_ioctl, protocol.last_var, protocol.last_error));
        return Err(e);
    }
    if let Ok(v) = protocol.get_var("ver", 128) {
        let v = v.split(|&b| b == 0 || b == b'\n').next().unwrap_or(&[]);
        print_line(format_args!("wifi: firmware {}", core::str::from_utf8(v).unwrap_or("?")));
    }
    let country = g.network.map_or(*b"GB", |n| n.country);
    let mut station = Station::new(protocol, country, None)?;
    station.automatic_retry = false;
    station.enable_apsta()?;
    if station.host.is_some() {
        // The firmware has no supplicant: the host runs the handshake, its
        // nonces from the RNG200 (bcm2711::rng).
        let mut seed = [0u8; 32];
        bcm2711::rng::secure_fill(&mut seed).map_err(|_| "wifi: no hardware randomness for the handshake")?;
        station.seed(seed);
        seed.fill(0);
    }
    let m = station.mac;
    print_line(format_args!(
        "wifi: station ready, country {}{}, mac {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        country[0] as char, country[1] as char, m[0], m[1], m[2], m[3], m[4], m[5]
    ));
    Ok(station)
}

/// smoltcp's view of the station.
pub(super) struct WNic<'a> {
    pub(super) w: &'a mut Wifi,
    pub(super) rx: &'a mut [u8; 2048],
}

pub(super) struct WTx<'a>(&'a mut Wifi);

impl phy::TxToken for WTx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = [0u8; 1536];
        let r = f(&mut frame[..len]);
        if let Some(s) = self.0.station.as_mut()
            && { #[cfg(feature = "wifi-radio")] { self.0.ap.running() || s.ap || s.state == State::Linked } #[cfg(not(feature = "wifi-radio"))] { s.ap || s.state == State::Linked } }
            && s.protocol.can_send()
        {
            match s.protocol.send_ethernet(&frame[..len]) {
                Ok(()) => self.0.frames_out = self.0.frames_out.wrapping_add(1),
                Err(e) => self.0.error = Some(e),
            }
        }
        r
    }
}

impl phy::Device for WNic<'_> {
    type RxToken<'a>
        = Rx<'a>
    where
        Self: 'a;
    type TxToken<'a>
        = WTx<'a>
    where
        Self: 'a;

    fn receive(&mut self, _now: Instant) -> Option<(Rx<'_>, WTx<'_>)> {
        let f = self.w.station.as_mut()?.protocol.receive_ethernet()?;
        let n = f.len().min(self.rx.len());
        self.rx[..n].copy_from_slice(&f[..n]);
        Some((Rx(&self.rx[..n]), WTx(self.w)))
    }

    fn transmit(&mut self, _now: Instant) -> Option<WTx<'_>> {
        let s = self.w.station.as_ref()?;
        (self.w.linked() && s.protocol.can_send()).then_some(WTx(self.w))
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = 1514;
        caps.max_burst_size = Some(1);
        caps
    }
}

// The Wi-Fi interface's own socket buffers: every service listens on both
// interfaces (genet3.rs pairs them), so each needs a second set. 214 KB of
// .bss with `gdb`.
pub(super) static mut CIV_RX: [u8; 4096] = [0; 4096];
pub(super) static mut CIV_TX: [u8; 4096] = [0; 4096];
pub(super) static mut RF_RX: [u8; 32768] = [0; 32768];
pub(super) static mut RF_TX: [u8; 4096] = [0; 4096];
pub(super) static mut FP_RX: [u8; 4096] = [0; 4096];
pub(super) static mut FP_TX: [u8; 4096] = [0; 4096];
pub(super) static mut PTR_RX: [u8; 4096] = [0; 4096];
pub(super) static mut PTR_TX: [u8; 256] = [0; 256];
#[cfg(feature = "gdb")]
pub(super) static mut GDB_RX: [u8; 4096] = [0; 4096];
#[cfg(feature = "gdb")]
pub(super) static mut GDB_TX: [u8; 16384] = [0; 16384];
pub(super) static mut CTL_RX: [u8; 65536] = [0; 65536];
pub(super) static mut CTL_TX: [u8; 65536] = [0; 65536];
#[cfg(feature = "ft8tap")]
pub(super) static mut FT8TAP_RX: [u8; 256] = [0; 256];
#[cfg(feature = "ft8tap")]
pub(super) static mut FT8TAP_TX: [u8; 8192] = [0; 8192];

pub(super) static mut AUDIO_RX: [u8; 256] = [0; 256];
pub(super) static mut AUDIO_TX: [u8; 8192] = [0; 8192];
static mut DHCP_RX_META: [smoltcp::socket::udp::PacketMetadata; 4] = [smoltcp::socket::udp::PacketMetadata::EMPTY;4];
static mut DHCP_TX_META: [smoltcp::socket::udp::PacketMetadata; 4] = [smoltcp::socket::udp::PacketMetadata::EMPTY;4];
static mut DHCP_RX: [u8;2048] = [0;2048];
static mut DHCP_TX: [u8;2048] = [0;2048];
/// Reused only after the old socket is removed from the single socket set.
pub(super) fn dhcp_socket() -> smoltcp::socket::udp::Socket<'static> {
    use smoltcp::socket::udp::{Socket, PacketBuffer};
    let mut s = unsafe { Socket::new(PacketBuffer::new(&mut (&mut *(&raw mut DHCP_RX_META))[..], &mut (&mut *(&raw mut DHCP_RX))[..]), PacketBuffer::new(&mut (&mut *(&raw mut DHCP_TX_META))[..], &mut (&mut *(&raw mut DHCP_TX))[..])) };
    let _ = s.bind(67); s
}
#[cfg(feature = "wifi-radio")]
#[path = "wifi3_radio.rs"]
mod radio;
