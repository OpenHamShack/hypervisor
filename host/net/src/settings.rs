//! Shared host settings. Core 3 owns persistence; other cores take snapshots.
use alloc::{format, string::String};
pub use cardstore::settings::{Ip, Result, Rf, Settings, TX_DISABLED, Text};
use cardstore::settings::{interface, ipv4, static_ip};
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
};
pub(crate) struct Shared<T> {
    locked: AtomicBool,
    value: UnsafeCell<T>,
}
unsafe impl<T: Send> Sync for Shared<T> {}
impl<T> Shared<T> {
    pub(crate) const fn new(value: T) -> Self {
        Self {
            locked: AtomicBool::new(false),
            value: UnsafeCell::new(value),
        }
    }
    fn try_with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        self.locked.compare_exchange(false,true,Ordering::Acquire,Ordering::Relaxed).ok()?;
        struct Guard<'a>(&'a AtomicBool);
        impl Drop for Guard<'_> {fn drop(&mut self) {self.0.store(false,Ordering::Release);}}
        let _guard=Guard(&self.locked);
        Some(f(unsafe {&mut *self.value.get()}))
    }
    pub(crate) fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        while self
            .locked
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        let result = f(unsafe { &mut *self.value.get() });
        self.locked.store(false, Ordering::Release);
        result
    }
}
static CURRENT: Shared<Option<Settings>> = Shared::new(None);
pub static REVISION: AtomicU32 = AtomicU32::new(0);
pub static ACCESS_REVISION: AtomicU32 = AtomicU32::new(0);
pub static READY: AtomicBool = AtomicBool::new(false);
pub static TEMPERATURE: AtomicU32 = AtomicU32::new(0);
pub static THROTTLED: AtomicU32 = AtomicU32::new(0);
pub static FREE_MIB: AtomicU32 = AtomicU32::new(0);
pub static CARD_OK: AtomicBool = AtomicBool::new(false);
static LOAD_ERROR: Shared<Option<&'static str>> = Shared::new(None);
pub static LOAD_DAMAGED: AtomicBool = AtomicBool::new(false);
pub static AUDIO_FLAGS: AtomicU32 = AtomicU32::new(7 | (100 << 8));
pub static BRIGHTNESS: AtomicU32 = AtomicU32::new(100);
pub static SLEEP_S: AtomicU32 = AtomicU32::new(600);
pub static RF_ENABLED: AtomicBool = AtomicBool::new(true);
pub static RESTART: AtomicBool = AtomicBool::new(false);
pub static APPLY_AFTER: AtomicU64 = AtomicU64::new(0);
/// Retain the original reason for diagnostics, including after recovery.
pub fn load_error() -> Option<&'static str> { LOAD_ERROR.with(|v| *v) }
pub fn recovery_needed() -> bool { LOAD_DAMAGED.load(Ordering::Acquire) }
// A settings save holds CURRENT through card I/O. Its network service points
// must use an independent copy of the committed policy if that lock is busy.
// Never borrow CURRENT reentrantly, and never release the writer's gate.
#[cfg(not(target_os="none"))]
extern crate std;
#[cfg(not(target_os="none"))]
std::thread_local! {static NETWORK_VIEW:core::cell::Cell<Option<(Settings,u32)>>=const {core::cell::Cell::new(None)};}
#[cfg(target_os="none")]
struct NetworkView(UnsafeCell<Option<(Settings,u32)>>);
#[cfg(target_os="none")]
unsafe impl Sync for NetworkView {}
#[cfg(target_os="none")]
static NETWORK_VIEW:NetworkView=NetworkView(UnsafeCell::new(None));
#[cfg(target_os="none")]
fn network_core()->bool {
    // nomem: physical core identity is fixed and independent of memory.
    let id:u64;unsafe {core::arch::asm!("mrs {}, mpidr_el1",out(reg) id,options(nomem,nostack));}id&0xff==3
}
fn network_view()->Option<(Settings,u32)> {
    #[cfg(target_os="none")] {if network_core() {unsafe {*NETWORK_VIEW.0.get()}} else {None}}
    #[cfg(not(target_os="none"))] {NETWORK_VIEW.with(|v|v.get())}
}
fn set_network_view(value:Option<(Settings,u32)>) {
    #[cfg(target_os="none")] {assert!(network_core());unsafe {*NETWORK_VIEW.0.get()=value;}}
    #[cfg(not(target_os="none"))] {NETWORK_VIEW.with(|v|v.set(value));}
}
/// Core 3's transport callback only: readers may fall back to a committed
/// snapshot while its card transaction owns the settings lock. No writers
/// may run inside this scope. Ordinary readers retain the lock semantics.
pub(crate) fn with_network_view<R>(view:(Settings,u32), run:impl FnOnce()->R)->R {
    assert!(network_view().is_none());set_network_view(Some(view));
    struct Guard;
    impl Drop for Guard {fn drop(&mut self){set_network_view(None);}}
    let _guard=Guard;run()
}
fn read_current()->(Settings,u32) {
    let read=|v:&mut Option<Settings>|(v.unwrap_or_default(),ACCESS_REVISION.load(Ordering::Acquire));
    if let Some((mut policy,revision))=network_view() {
        if let Some(current)=CURRENT.try_with(read) {return current;}
        let live=ACCESS_REVISION.load(Ordering::Acquire);
        // Fail closed if a concurrent access change committed after the view.
        if live!=revision {policy.access=u8::MAX;}
        return (policy,live);
    }
    CURRENT.with(read)
}
pub fn snapshot() -> Settings {read_current().0}
/// Read policy and revocation generation together, including in transport.
pub fn access_policy() -> (Settings,u32) {read_current()}
fn same_access(a: &Settings, b: &Settings) -> bool {
    a.access == b.access && a.pin == b.pin && a.host_count == b.host_count && a.hosts == b.hosts
}
fn notify(s: Settings, access_changed: bool) {
    if access_changed {
        ACCESS_REVISION.fetch_add(1, Ordering::Release);
    }
    crate::roles::apply(if s.split {
        crate::roles::Layout::Split
    } else {
        crate::roles::Layout::Single
    });
    crate::ctl::DECK_LIGHT.store(s.deck_light, Ordering::Relaxed);
    crate::ctl::DECK_TURN.store((s.deck_turn / 90) as u8, Ordering::Relaxed);
    BRIGHTNESS.store(s.brightness as u32, Ordering::Relaxed);
    SLEEP_S.store(s.sleep_s, Ordering::Relaxed);
    AUDIO_FLAGS.store(
        s.audio
            .iter()
            .enumerate()
            .fold((s.volume as u32) << 8, |v, (i, on)| v | ((*on as u32) << i)),
        Ordering::Relaxed,
    );
    REVISION.fetch_add(1, Ordering::Release);
}
/// One boot load, before any local or remote writer can run. A damaged file
/// deliberately locks access; that boot-only policy is never persisted.
pub fn initialize(loaded: Result<Option<Settings>>) -> Result<()> {
    CURRENT.with(|v| {
        if v.is_some() {
            return Err("settings already loaded");
        }
        let s = match loaded {
            Ok(Some(s)) => {
                CARD_OK.store(true, Ordering::Relaxed);
                s
            }
            Ok(None) => {
                CARD_OK.store(true, Ordering::Relaxed);
                Settings::default()
            }
            Err(reason) => {
                LOAD_ERROR.with(|v| *v = Some(reason));
                LOAD_DAMAGED.store(true, Ordering::Release);
                Settings {
                    access: 2,
                    ..Settings::default()
                }
            }
        };
        *v = Some(s);
        notify(s, true);
        READY.store(true, Ordering::Release);
        Ok(())
    })
}
/// The single save/publication gate. Ordinary writers may edit only non-access
/// fields. Build their candidate here, from the latest loaded settings, and
/// hold the owner lock through the verified save. Never call snapshot in save.
fn edit_current<R>(
    current: &mut Option<Settings>,
    access_command: bool,
    edit: impl FnOnce(&mut Settings) -> Result<R>,
    save: impl FnOnce(&Settings) -> Result<()>,
) -> Result<R> {
    let old = current.as_ref().ok_or("settings not loaded")?;
    let mut candidate = *old;
    let result = edit(&mut candidate)?;
    if !access_command && !same_access(old, &candidate) {
        return Err("only access commands may change access, pin or hosts");
    }
    if candidate == *old {
        return Ok(result);
    }
    candidate.validate()?;
    save(&candidate)?;
    *current = Some(candidate);
    Ok(result)
}
pub fn modify(
    edit: impl FnOnce(&mut Settings) -> Result<()>,
    save: impl FnOnce(&Settings) -> Result<()>,
) -> Result<()> {
    CURRENT.with(|v| {
        let before = *v;
        edit_current(v, false, edit, save)?;
        if *v != before {
            notify(v.unwrap(), false);
        }
        Ok(())
    })
}
/// Runtime-only publication also passes the access guard (e.g. layout restore).
pub fn publish(s: Settings) -> Result<()> {
    modify(
        |candidate| {
            *candidate = s;
            Ok(())
        },
        |_| Ok(()),
    )
}
/// A factory reset must first be authorized by an explicit access open.
pub fn reset_allowed() -> bool {
    same_access(&snapshot(), &Settings::default())
}
pub fn load<D: fatfs::BlockDevice>(dev: D) -> Result<Option<Settings>> {
    crate::radios::host_load(dev)
}
/// A fresh transaction on the card, used by speaker, deck and layout saves.
pub fn modify_on<D: fatfs::BlockDevice>(
    dev: D,
    edit: impl FnOnce(&mut Settings) -> Result<()>,
) -> Result<()> {
    modify(edit, |candidate| crate::radios::host_save(dev, candidate))
}
pub fn ip(i: usize) -> Option<Ip> {
    snapshot().ip[i]
}
pub fn ntp() -> [u8; 4] {
    snapshot().ntp
}
fn radio(n: &str) -> Result<usize> {
    input::tiles::find(n).ok_or("radio is ic7300|ic9700|ic705|ic7610")
}
fn percent(n: &str) -> Result<u8> {
    n.parse::<u8>()
        .ok()
        .filter(|n| *n <= 100)
        .ok_or("percentage is 0 to 100")
}
fn on(n: &str) -> Result<bool> {
    match n {
        "on" => Ok(true),
        "off" => Ok(false),
        _ => Err("use on|off"),
    }
}
/// Parsing edits a private candidate. Publication follows a successful save.
/// Invalid static address values explicitly replace that interface with DHCP.
pub fn change(s: &mut Settings, line: &str) -> Result<Option<&'static str>> {
    let mut w = line.split_ascii_whitespace();
    let verb = w.next().ok_or("empty command")?;
    let mut warning = None;
    match verb {
        "update" => match w.next() {
            Some("url") => {
                let value = w.next().ok_or("missing update URL")?;
                #[cfg(feature="self-update")] if value != "off" { crate::update::http::Url::parse(value)?; }
                s.update_url = Text::new(if value == "off" { "" } else { value })?;
            },
            Some("auto") => s.update_auto = on(w.next().ok_or("use on|off")?)?,
            _ => return Err("update url URL|off, update auto on|off"),
        },
        "net" => match w.next() {
            Some("ip") => {
                let i = interface(w.next().ok_or("missing interface")?)?;
                let address = w.next().ok_or("missing address")?;
                if address == "dhcp" {
                    s.ip[i] = None;
                } else {
                    let gw = w.next().ok_or("missing gateway")?;
                    let dns = w.next().ok_or("missing DNS")?;
                    match static_ip(address, gw, dns) {
                        Ok(ip) => s.ip[i] = Some(ip),
                        Err(_) => {
                            s.ip[i] = None;
                            warning = Some("invalid static address; DHCP selected");
                        }
                    }
                }
            }
            Some("hostname") => s.hostname = Text::new(w.next().ok_or("missing hostname")?)?,
            Some("layout") => {
                s.split = match w.next() {
                    Some("single") => false,
                    Some("split") => true,
                    _ => return Err("net layout single|split"),
                }
            }
            _ => return Err("net ip IFACE dhcp|ADDR/MASK GW DNS, net hostname NAME"),
        },
        "cw-input" => match w.next() {
            Some("on") => s.cw_input.enabled = true,
            Some("off") => s.cw_input.enabled = false,
            Some("device") => {
                let hex = |v: Option<&str>| u16::from_str_radix(v.ok_or("missing USB ID")?, 16).map_err(|_| "USB IDs are hexadecimal");
                s.cw_input.vendor = hex(w.next())?; s.cw_input.product = hex(w.next())?;
            }
            Some("keys") => {
                for k in &mut s.cw_input.keys { *k = u8::from_str_radix(w.next().ok_or("missing HID usage")?, 16).map_err(|_| "HID usage is hexadecimal")?; }
            }
            Some("serial") => {
                for k in &mut s.cw_input.serial { *k = match w.next() { Some("dcd") => 0, Some("dsr") => 1, Some("ri") => 3, _ => return Err("serial lines are dcd|dsr|ri; CDC has no CTS") }; }
            }
            _ => return Err("cw-input on|off|device VID PID|keys TIP RING|serial TIP RING"),
        },
        "audio" => match (w.next(), w.next()) {
            (Some("speakers"), Some("forget")) => s.usb_speakers.fill(cardstore::settings::UsbSpeaker::EMPTY),
            (Some("volume"), Some(n)) => s.volume = percent(n)?,
            (Some("out"), Some(name)) => {
                let i = match name {
                    "hdmi" => 0,
                    "usb" => 1,
                    "network" => 2,
                    _ => return Err("audio out hdmi|usb|network on|off"),
                };
                s.audio[i] = on(w.next().ok_or("missing on|off")?)?;
            }
            _ => return Err("audio out hdmi|usb|network on|off, audio volume 0..100"),
        },
        "display" => match (w.next(), w.next()) {
            (Some("brightness"), Some(n)) => s.brightness = percent(n)?,
            (Some("sleep"), Some(n)) => {
                s.sleep_s = n.parse().map_err(|_| "sleep seconds 0..86400 (0 never)")?
            }
            (Some("deck-light"), Some(n)) => s.deck_light = percent(n)?,
            (Some("deck-turn"), Some(n)) => {
                s.deck_turn = n.parse().map_err(|_| "rotation 0|90|180|270")?
            }
            _ => return Err("display brightness|sleep|deck-light|deck-turn VALUE"),
        },
        "access" => match w.next() {
            Some("open") => {
                s.access = 0;
                s.pin.clear();
                s.host_count = 0;
                s.hosts.fill([0; 4]);
            }
            Some("pin" | "token") => {
                s.pin = Text::new(
                    line.strip_prefix("access pin ")
                        .or_else(|| line.strip_prefix("access token "))
                        .ok_or("missing shared token")?,
                )?;
                s.access = 1;
                return s.validate().map(|_| None);
            }
            Some("hosts") => {
                s.hosts = [[0; 4]; 8];
                s.host_count = 0;
                for host in w.by_ref() {
                    if s.host_count == 8 {
                        return Err("eight allowed hosts maximum");
                    }
                    s.hosts[s.host_count as usize] = ipv4(host)?;
                    s.host_count += 1;
                }
                s.access = 2;
                s.pin.clear();
            }
            _ => return Err("access open|token VALUE|hosts IP... (pin is an alias)"),
        },
        "startup" => {
            s.startup = match w.next() {
                Some("picker") => 0,
                Some("last") => 1,
                Some(n) => radio(n)? as u8 + 2,
                None => return Err("startup picker|last|RADIO"),
            }
        }
        "clock" => match w.next() {
            Some("ntp") => {
                let n = w.next().ok_or("clock ntp default|IP")?;
                s.ntp = if n == "default" { [0; 4] } else { ipv4(n)? };
            }
            Some("offset") => {
                s.utc_offset = w
                    .next()
                    .ok_or("offset minutes")?
                    .parse()
                    .map_err(|_| "offset minutes -720..840")?;
                s.zone = Text::new(w.next().ok_or("zone label")?)?;
            }
            _ => return Err("clock ntp default|IP, clock offset MINUTES LABEL (radio stays UTC)"),
        },
        "rf" => {
            let i = radio(w.next().ok_or("missing radio")?)?;
            let kind = w.next().ok_or("rf RADIO off|kiwi|iq SOURCE")?;
            s.rf[i] = match kind {
                "off" => Rf::off(),
                "kiwi" | "iq" => {
                    let prefix = format!("rf {} {kind} ", input::tiles::RADIOS[i].name);
                    s.rf[i] = Rf {
                        kind: if kind == "kiwi" { 1 } else { 2 },
                        source: Text::new(line.strip_prefix(&prefix).ok_or("missing source")?)?,
                    };
                    return s.validate().map(|_| None);
                }
                _ => return Err("rf RADIO off|kiwi|iq SOURCE"),
            };
        }
        _ => return Err("unknown setting"),
    }
    if w.next().is_some() {
        return Err("trailing arguments");
    }
    s.validate()?;
    Ok(warning)
}
pub fn update(
    line: &str,
    save: impl FnOnce(&Settings) -> Result<()>,
) -> Result<Option<&'static str>> {
    CURRENT.with(|v| {
        let old = v.ok_or("settings not loaded")?;
        let explicit_access = line.split_ascii_whitespace().next() == Some("access");
        let warning = edit_current(
            v,
            explicit_access,
            |candidate| change(candidate, line),
            save,
        )?;
        if v.unwrap() != old {
            notify(v.unwrap(), !same_access(&old, &v.unwrap()));
        }
        // Only a deliberately chosen, verified policy dismisses recovery.
        // A failed save leaves both the warning and the locked policy intact.
        if explicit_access { LOAD_DAMAGED.store(false, Ordering::Release); }
        Ok(warning)
    })
}
pub fn public(s: &Settings) -> String {
    use core::fmt::Write;
    let mut out = format!(
        "ok hostname={} layout={} hdmi={} usb={} network={} volume={} brightness={} sleep={} deck_light={} deck_turn={} access={} startup={} ntp={}.{}.{}.{} offset={} zone={} radio_clock=UTC tx=disabled",
        s.hostname.as_str(),
        if s.split { "split" } else { "single" },
        s.audio[0] as u8,
        s.audio[1] as u8,
        s.audio[2] as u8,
        s.volume,
        s.brightness,
        s.sleep_s,
        s.deck_light,
        s.deck_turn,
        ["open", "pin", "hosts"][s.access as usize],
        match s.startup {
            0 => "picker",
            1 => "last",
            n => input::tiles::RADIOS[n as usize - 2].name,
        },
        s.ntp[0],
        s.ntp[1],
        s.ntp[2],
        s.ntp[3],
        s.utc_offset,
        s.zone.as_str()
    );
    let _ = write!(out, " cw_input={} cw_device={:04x}:{:04x} cw_keys={:02x},{:02x} cw_serial={},{}",
        s.cw_input.enabled as u8, s.cw_input.vendor, s.cw_input.product,
        s.cw_input.keys[0], s.cw_input.keys[1], s.cw_input.serial[0], s.cw_input.serial[1]);
    for (i, name) in ["builtin", "wifi", "usb"].iter().enumerate() {
        match s.ip[i] {
            None => {
                let _ = write!(out, " {name}_ip=dhcp");
            }
            Some(ip) => {
                let a = ip.address;
                let g = ip.gateway;
                let d = ip.dns;
                let _ = write!(
                    out,
                    " {name}_ip={}.{}.{}.{}/{} {name}_gw={}.{}.{}.{} {name}_dns={}.{}.{}.{}",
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
            }
        }
    }
    for i in 0..s.host_count as usize {
        let a = s.hosts[i];
        let _ = write!(out, " host{i}={}.{}.{}.{}", a[0], a[1], a[2], a[3]);
    }
    for (i, rf) in s.rf.iter().enumerate() {
        let _ = write!(
            out,
            " rf{i}={}:{}",
            rf.kind,
            hex(rf.source.as_str().as_bytes())
        );
    }
    let _ = write!(out, " usb_speakers_saved={}", s.usb_speakers.iter().filter(|k| **k != cardstore::settings::UsbSpeaker::EMPTY).count());
    out.push('\n');
    out
}
fn hex(b: &[u8]) -> String {
    use core::fmt::Write;
    let mut out = String::new();
    for c in b {
        let _ = write!(out, "{c:02x}");
    }
    out
}
pub fn read_only(line: &str) -> bool {
    matches!(
        line,
        "settings"
            | "settings get"
            | "audio status"
            | "display status"
            | "access status"
            | "startup status"
            | "clock status"
            | "rf status"
            | "system status"
            | "system log"
            | "diagnostics"
    )
}
struct Job {
    line: [u8; 512],
    len: usize,
    body: [u8; 128],
    body_len: usize,
    pending: bool,
    reply: Text<4096>,
    sequence: u32,
}
static JOB: Shared<Job> = Shared::new(Job {
    line: [0; 512],
    len: 0,
    body: [0; 128],
    body_len: 0,
    pending: false,
    reply: Text::empty(),
    sequence: 0,
});
pub fn request(line: &[u8], body: &[u8]) -> bool {
    JOB.with(|j| {
        if j.pending || line.len() > 512 || body.len() > 128 {
            return false;
        }
        j.line.fill(0);
        j.body.fill(0);
        j.line[..line.len()].copy_from_slice(line);
        j.body[..body.len()].copy_from_slice(body);
        j.len = line.len();
        j.body_len = body.len();
        j.pending = true;
        true
    })
}
pub fn take() -> Option<([u8; 512], usize, [u8; 128], usize)> {
    JOB.with(|j| {
        if !j.pending {
            None
        } else {
            let job = (j.line, j.len, j.body, j.body_len);
            j.line.fill(0);
            j.body.fill(0);
            Some(job)
        }
    })
}
pub fn complete(reply: &str) {
    JOB.with(|j| {
        j.reply = Text::new(reply.trim_end())
            .unwrap_or_else(|_| Text::new("err reply too large").unwrap());
        j.pending = false;
        j.sequence = j.sequence.wrapping_add(1);
    });
}
pub fn result() -> (u32, Text<4096>) {
    JOB.with(|j| (j.sequence, j.reply))
}
/// Temporarily remove DHCP while polling a static interface. The socket is
/// restored after poll without dispatch, preserving all other socket handles.
#[derive(Default)]
pub struct AddressMode<'a> {
    seen: Option<Option<Ip>>,
    parked: Option<smoltcp::socket::dhcpv4::Socket<'a>>,
}
impl<'a> AddressMode<'a> {
    pub fn apply(
        &mut self,
        desired: Option<Ip>,
        iface: &mut smoltcp::iface::Interface,
        sockets: &mut smoltcp::iface::SocketSet<'a>,
        dhcp: smoltcp::iface::SocketHandle,
    ) -> bool {
        use smoltcp::wire::{IpCidr, Ipv4Address};
        let desired = desired.filter(|i| i.valid());
        if self.seen != Some(desired) {
            if self.seen.is_some() || desired.is_some() {
                iface.update_ip_addrs(|a| a.clear());
                iface.routes_mut().remove_default_ipv4_route();
                sockets
                    .get_mut::<smoltcp::socket::dhcpv4::Socket>(dhcp)
                    .reset();
            }
            self.seen = Some(desired);
            if let Some(ip) = desired {
                iface.update_ip_addrs(|a| {
                    let _ = a.push(IpCidr::new(Ipv4Address::from(ip.address).into(), ip.prefix));
                });
                if ip.gateway != [0; 4] {
                    let _ = iface
                        .routes_mut()
                        .add_default_ipv4_route(Ipv4Address::from(ip.gateway));
                }
            }
        }
        if desired.is_some() {
            if let smoltcp::socket::Socket::Dhcpv4(d) = sockets.remove(dhcp) {
                self.parked = Some(d);
            } else {
                unreachable!()
            }
        }
        desired.is_none()
    }
    pub fn active(&self) -> Option<Ip> {
        self.seen.flatten()
    }
    pub fn restore(
        &mut self,
        sockets: &mut smoltcp::iface::SocketSet<'a>,
        dhcp: &mut smoltcp::iface::SocketHandle,
    ) {
        if let Some(d) = self.parked.take() {
            *dhcp = sockets.add(d);
        }
    }
}
pub fn audio(i: usize) -> (bool, u32) {
    let a = AUDIO_FLAGS.load(Ordering::Relaxed);
    (a & (1 << i) != 0, (a >> 8) & 255)
}
pub fn scale_pcm(input: &[i16], out: &mut [i16], volume: u32) {
    for (a, b) in input.iter().zip(out) {
        *b = (*a as i32 * volume as i32 / 100) as i16;
    }
}
pub struct NetworkSink;
impl hv_core::pcm::PcmSink for NetworkSink {
    fn push(&self, pcm: &[i16]) -> usize {
        let (on, volume) = audio(2);
        if on {
            for chunk in pcm.chunks(256) {
                let mut scaled = [0; 256];
                scale_pcm(chunk, &mut scaled, volume);
                crate::links::AUDIO.push(&scaled[..chunk.len()]);
            }
        }
        pcm.len()
    }
}
pub static DIAG_TEST: AtomicU32 = AtomicU32::new(0);
static DIAG_REPLY: Shared<Text<2048>> = Shared::new(Text::empty());
pub fn diagnostic_reply() -> Text<2048> {
    DIAG_REPLY.with(|s| *s)
}
pub fn diagnostic_done(reply: &str) {
    DIAG_REPLY.with(|s| *s = Text::new(reply.trim_end()).unwrap_or_else(|_| Text::empty()));
    JOB.with(|j| {
        j.reply = Text::new(reply.trim_end()).unwrap_or_else(|_| Text::empty());
        j.sequence = j.sequence.wrapping_add(1);
    });
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn token_alias_uses_existing_card_format_and_open_clears_the_secret() {
        let mut token = Settings::default();
        assert_eq!(token.access, 0);
        assert!(token.pin.as_str().is_empty());
        let mut pin = token;
        change(&mut token, "access token invented secret 42").unwrap();
        change(&mut pin, "access pin invented secret 42").unwrap();
        assert_eq!(token.encode().unwrap(), pin.encode().unwrap());
        let saved = Settings::decode(&token.encode().unwrap()).unwrap();
        assert_eq!(saved.access, 1);
        assert_eq!(saved.pin.as_str(), "invented secret 42");
        assert!(!public(&saved).contains("invented"));
        assert!(change(&mut token, "access token abc").is_err());
        assert!(change(&mut token, "access token bad\nvalue").is_err());
        change(&mut token, "access open").unwrap();
        assert_eq!(token.access, 0);
        assert!(token.pin.as_str().is_empty());
    }
    #[test]
    fn parsing_and_secret_free_status() {
        let mut s = Settings::default();
        for c in [
            "net hostname test-pi",
            "net ip builtin 10.42.0.2/24 10.42.0.1 10.42.0.1",
            "audio out usb off",
            "audio volume 37",
            "display sleep 0",
            "access pin invented secret 42",
            "startup last",
            "clock offset 60 CET",
            "rf ic7300 iq demo/example.wav",
        ] {
            change(&mut s, c).unwrap();
        }
        assert_eq!(s.volume, 37);
        assert!(!s.audio[1]);
        let public = public(&s);
        assert!(!public.contains("invented"));
        assert!(!public.contains("secret"));
        assert!(public.contains("radio_clock=UTC"));
        assert!(public.contains("tx=disabled"));
        assert!(change(&mut s, "display deck-turn 45").is_err());
        assert!(change(&mut s, "audio volume 101").is_err());
        assert!(change(&mut s, "net hostname a trailing").is_err());
    }
    #[test]
    fn invalid_ip_selects_dhcp() {
        let mut s = Settings::default();
        change(&mut s, "net ip usb 10.2.0.2/24 10.2.0.1 0.0.0.0").unwrap();
        assert!(s.ip[2].is_some());
        assert!(
            change(&mut s, "net ip usb 999.2.0.2/24 10.2.0.1 0.0.0.0")
                .unwrap()
                .is_some()
        );
        assert!(s.ip[2].is_none());
    }

}

#[cfg(test)]
mod response_tests {
    #[test]
    fn a_full_scan_screenful_is_not_truncated_by_the_mailbox() {
        let text = alloc::string::String::from_utf8(alloc::vec![b'x';3200]).unwrap();
        super::complete(&text);
        assert_eq!(super::result().1.as_str(), text);
    }
}

#[cfg(test)]
mod persistence_guard_tests {
    use super::*;
    #[test]
    fn pre_ready_and_stale_candidates_cannot_overwrite_access() {
        let mut current = None;
        assert_eq!(
            edit_current(
                &mut current,
                false,
                |_| Ok(()),
                |_| panic!("pre-READY write")
            ),
            Err("settings not loaded")
        );
        let mut protected = Settings::default();
        change(&mut protected, "access token synthetic-old-token").unwrap();
        let mut stale = protected;
        current = Some(protected);
        edit_current(&mut current, true, |s| change(s, "access open"), |_| Ok(())).unwrap();
        // The old whole-snapshot save/publish path restores the old lock:
        stale.volume = 27;
        let old_path = Settings::decode(&stale.encode().unwrap()).unwrap();
        assert!(!crate::access::Session::new().allowed_with(&old_path, [10, 0, 0, 2], 1));
        // The real persistence/publication gate refuses it before card I/O.
        let open = current;
        assert!(
            edit_current(
                &mut current,
                false,
                |s| {
                    *s = stale;
                    Ok(())
                },
                |_| panic!("access overwrite reached card")
            )
            .is_err()
        );
        assert!(current == open);
        for field in 0..4 {
            assert!(
                edit_current(
                    &mut current,
                    false,
                    |s| {
                        match field {
                            0 => s.access = 1,
                            1 => s.pin = Text::new("synthetic-token").unwrap(),
                            2 => s.host_count = 1,
                            _ => s.hosts[7] = [10, 0, 0, 9],
                        }
                        Ok(())
                    },
                    |_| panic!("access mutation reached card")
                )
                .is_err()
            );
            assert!(current == open);
        }
        edit_current(
            &mut current,
            false,
            |s| {
                s.volume = 27;
                Ok(())
            },
            |_| Ok(()),
        )
        .unwrap();
        assert!(same_access(&current.unwrap(), &open.unwrap()));
        assert_eq!(current.unwrap().volume, 27);
    }
    #[test]
    fn failed_save_keeps_the_loaded_candidate() {
        let mut current = Some(Settings::default());
        let before = current;
        assert_eq!(
            edit_current(
                &mut current,
                false,
                |s| change(s, "display brightness 43"),
                |_| Err("card unavailable")
            ),
            Err("card unavailable")
        );
        assert!(current == before);
    }
}

#[cfg(test)]
mod network_read_tests {
    use super::*;
    #[test]
    fn network_policy_and_ip_readers_do_not_wait_on_the_active_settings_save() {
        let mut committed=Settings::default();
        committed.access=1;
        committed.pin=Text::new("synthetic-token").unwrap();
        committed.ntp=[10,0,0,9];
        let revision=ACCESS_REVISION.load(Ordering::Acquire);
        // This is the real owner gate, held exactly as modify/update hold it
        // through card I/O. The transport sees a separate committed copy.
        CURRENT.with(|_| {
            with_network_view((committed,revision),|| {
                assert!(snapshot()==committed);
                assert!(access_policy()==(committed,revision));
                assert_eq!(ntp(),committed.ntp);
                assert_eq!(ip(0),committed.ip[0]);
                let mut session=crate::access::Session::new();
                assert!(!session.allowed([10,0,0,2]));
            });
        });
        assert!(network_view().is_none());
    }
}
