//! Network selection and the control service, independent of SDIO and time.
//! One owner on core 3; a future IC-705 menu can suspend policy and call
//! Station::join with its own credential without changing the driver API.
use crate::{
    ctl::WifiCmd,
    wifi_config::{self as config, Config, Profile, Result},
};
use alloc::{format, string::String, vec::Vec};
use cyw43::station::{Network, Security, State};

pub const AP_AFTER_MS: u64 = 30_000;
pub const SCAN_EVERY_MS: u64 = 10_000;
pub const AP_ADDR: [u8; 4] = [192, 168, 4, 1];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Scan,
    Join(usize),
    StartAp,
    StopAp,
}
pub fn action_log(action: Action) -> Option<&'static str> {
    match action {
        Action::Scan => None,
        Action::Join(_) => Some("wifi: joining a saved network"),
        Action::StartAp => Some("wifi: recovery AP ready; control and all services at 192.168.4.1"),
        Action::StopAp => Some("wifi: saved network linked; recovery AP stopped"),
    }
}

pub struct Policy {
    outage: Option<u64>,
    next_scan: u64,
    attempts: u8,
    scanning: bool,
    pub ap: bool,
    pub selected: Option<usize>,
    /// Ownership hook for the future 705 WLAN menu. The menu's settings
    /// win until released; it can still use Station::join directly.
    pub external_owner: bool,
}
impl Policy {
    pub fn new(now: u64) -> Self {
        Self {
            outage: Some(now),
            next_scan: now,
            attempts: 0,
            scanning: false,
            ap: false,
            selected: None,
            external_owner: false,
        }
    }
    pub fn changed(&mut self, now: u64) {
        self.attempts = 0;
        self.selected = None;
        self.next_scan = now;
    }
    pub fn scanned(&mut self) {
        self.scanning = false;
    }
    pub fn step(
        &mut self,
        now: u64,
        state: State,
        scanning: bool,
        cfg: &Config,
        heard: &[Network],
    ) -> Option<Action> {
        if self.external_owner {
            return None;
        }
        if state == State::Linked {
            self.outage = None;
            self.attempts = 0;
            if self.ap {
                self.ap = false;
                return Some(Action::StopAp);
            }
            return None;
        }
        if self.outage.is_none() {
            self.outage = Some(now);
            self.attempts = 0;
            self.selected = None;
            self.next_scan = now + SCAN_EVERY_MS;
            self.scanning = true;
            return Some(Action::Scan);
        }
        let since = *self.outage.get_or_insert(now);
        // A slow/key-rejected join must not make recovery wait forever.
        if !self.ap && now.saturating_sub(since) >= AP_AFTER_MS {
            self.ap = true;
            return Some(Action::StartAp);
        }
        if state == State::Joining || scanning {
            return None;
        }
        if self.scanning {
            return None;
        } // owner calls scanned after completion
        if matches!(state, State::Failed | State::Lost) {
            self.selected = None;
        }
        if let Some(i) = strongest(cfg, heard, self.attempts) {
            self.attempts |= 1 << i;
            self.selected = Some(i);
            return Some(Action::Join(i));
        }
        if now >= self.next_scan {
            self.attempts = 0;
            self.next_scan = now + SCAN_EVERY_MS;
            self.scanning = true;
            return Some(Action::Scan);
        }
        None
    }
}

pub fn strongest(cfg: &Config, heard: &[Network], tried: u8) -> Option<usize> {
    let mut best: Option<(usize, i16)> = None;
    for (i, p) in cfg.networks.iter().enumerate() {
        if tried & (1 << i) != 0 {
            continue;
        }
        let rssi = heard
            .iter()
            .filter(|n| {
                n.ssid == p.credential.ssid
                    && n.security
                        == if p.credential.secure() {
                            Security::Wpa2
                        } else {
                            Security::Open
                        }
            })
            .map(|n| n.rssi)
            .max();
        if let Some(rssi) = rssi
            && best.is_none_or(|(_, old)| rssi > old) {
            best = Some((i, rssi));
            break;
        }
    }
    best.map(|(i, _)| i)
}

/// Status contains only public fields and is the sole source of replies.
pub struct Status {
    pub mode: &'static str,
    pub ssid: Vec<u8>,
    pub rssi: Option<i32>,
    pub address: [u8; 4],
    pub scanning: bool,
}
pub struct Control {
    pub config: Config,
    builtin: Option<Vec<u8>>,
    pub status: Status,
    pub heard: Vec<Network>,
    pub scan_requested: bool,
    pub revision: u32,
}
impl Control {
    pub fn new(config: Config, builtin: Option<Vec<u8>>) -> Self {
        Self {
            config,
            builtin,
            status: Status {
                mode: "starting",
                ssid: Vec::new(),
                rssi: None,
                address: [0; 4],
                scanning: false,
            },
            heard: Vec::new(),
            scan_requested: false,
            revision: 0,
        }
    }
    /// A failed persistence leaves both the running and saved settings alone.
    /// The closure cannot see request text; errors are static, never echoed.
    pub fn execute(
        &mut self,
        cmd: WifiCmd<'_>,
        body: &[u8],
        save: impl FnOnce(&Config) -> Result<()>,
    ) -> String {
        match self.apply(cmd, body, save) {
            Ok(s) => s,
            Err(e) => format!("err {e}\n"),
        }
    }
    fn apply(
        &mut self,
        cmd: WifiCmd<'_>,
        body: &[u8],
        save: impl FnOnce(&Config) -> Result<()>,
    ) -> Result<String> {
        use core::fmt::Write;
        match cmd {
            WifiCmd::Status => {
                let s = &self.status;
                Ok(format!(
                    "ok mode={} ssid={} rssi={} address={}.{}.{}.{} scanning={}\n",
                    s.mode,
                    if s.ssid.is_empty() {
                        String::from("-")
                    } else {
                        config::hex(&s.ssid)
                    },
                    s.rssi.map_or(String::from("unknown"), |r| format!("{r}")),
                    s.address[0],
                    s.address[1],
                    s.address[2],
                    s.address[3],
                    s.scanning as u8
                ))
            }
            WifiCmd::List => {
                let mut s = String::from("ok");
                for p in &self.config.networks {
                    let _ = write!(s, " {}", config::hex(&p.credential.ssid));
                }
                s.push('\n');
                Ok(s)
            }
            WifiCmd::Scan | WifiCmd::ScanResults => {
                if cmd == WifiCmd::Scan {
                    self.scan_requested = true;
                }
                let mut s = format!(
                    "ok scanning={}",
                    (self.status.scanning || self.scan_requested) as u8
                );
                for n in &self.heard {
                    let security = match n.security {
                        Security::Open => "open",
                        Security::Wpa2 => "wpa2",
                        Security::Unsupported => "unsupported",
                    };
                    let _ = write!(
                        s,
                        " {},{},{},{}",
                        config::hex(&n.ssid),
                        n.rssi,
                        n.channel,
                        security
                    );
                }
                s.push('\n');
                Ok(s)
            }
            WifiCmd::Add { len } | WifiCmd::ApKey { len } => {
                if len != body.len() {
                    return Err("wifi: body length mismatch");
                }
                let mut next = self.config.clone();
                if matches!(cmd, WifiCmd::Add { .. }) {
                    next.add(Profile::decode(body)?)?;
                } else {
                    config::check_ap_key(body)?;
                    next.ap_key = body.to_vec();
                }
                save(&next)?;
                self.config = next;
                self.revision = self.revision.wrapping_add(1);
                Ok(String::from("ok saved\n"))
            }
            WifiCmd::Priority {from,to}=>{let mut next=self.config.clone();if from>=next.networks.len()||to>=next.networks.len(){return Err("wifi: priority index out of range (zero based)");}let p=next.networks.remove(from);next.networks.insert(to,p);save(&next)?;self.config=next;self.revision=self.revision.wrapping_add(1);Ok(String::from("ok saved\n"))},
            WifiCmd::Forget { ssid } => {
                let decoded;
                let ssid = if let Some(hex) = ssid.strip_prefix(b"hex:") {
                    decoded = config::unhex(hex)?;
                    &decoded
                } else {
                    ssid
                };
                let mut next = self.config.clone();
                next.forget(ssid)?;
                if self.builtin.as_deref() == Some(ssid) {
                    next.suppress_builtin(ssid)?;
                }
                save(&next)?;
                self.config = next;
                self.revision = self.revision.wrapping_add(1);
                Ok(String::from("ok forgotten\n"))
            }
        }
    }
}
