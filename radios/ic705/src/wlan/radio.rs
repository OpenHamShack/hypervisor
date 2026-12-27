//! The traced menu configuration (§7 of ref/ic705-wlan-simplelink-spec.md).
//! No credential bytes enter opcode logs, counters or Debug output.
use super::{Lan, Msg, Nwp};
use hv_core::wifi_radio::{Action, Address, Ap, Credential, Feedback, Link, Request, State};

pub struct Radio {
    request: Request,
    profile: Option<Credential>,
    current: Option<Credential>,
    station_address: Option<Address>,
    ap: Ap,
    feedback: Feedback,
    controlled: bool,
    connected_event: bool,
    failed_event: bool,
    bootstrap: bool,
    scan_wanted: bool,
    scan: hv_core::wifi_radio::Scan,
}
impl Radio {
    pub const fn new() -> Self {
        Self {
            request: Request::NONE,
            profile: None,
            current: None,
            station_address: None,
            ap: Ap::EMPTY,
            feedback: Feedback::NONE,
            controlled: false,
            connected_event: false,
            failed_event: false,
            bootstrap: false,
            scan_wanted: false,
            scan: hv_core::wifi_radio::Scan::EMPTY,
        }
    }
    fn request(&mut self, action: Action) {
        if self.request.action == action {
            return;
        }
        self.request = Request {
            epoch: self.request.epoch.wrapping_add(1).max(1),
            action,
        };
        self.feedback = Feedback::NONE;
        self.connected_event = false;
        self.failed_event = false;
        self.bootstrap = false;
    }
    pub fn stop(&mut self) {
        self.current = None;
        self.bootstrap = false;
        if self.controlled {
            self.request(Action::Stop);
        }
    }
}

fn u16_at(d: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(d.get(at..at + 2)?.try_into().ok()?))
}
fn u32_at(d: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(at..at + 4)?.try_into().ok()?))
}
fn address(d: &[u8]) -> Option<Address> {
    let a = Address {
        ip: u32_at(d, 0)?.to_be_bytes(),
        mask: u32_at(d, 4)?.to_be_bytes(),
        gateway: u32_at(d, 8)?.to_be_bytes(),
        dns: u32_at(d, 12)?.to_be_bytes(),
    };
    a.prefix()?;
    Some(a)
}
fn credential(d: &[u8], profile: bool) -> Option<Credential> {
    let (security, n, k, at) = if profile {
        (
            u16_at(d, 0)?.try_into().ok()?,
            *d.get(2)? as usize,
            *d.get(10)? as usize,
            12,
        )
    } else {
        (*d.first()?, *d.get(1)? as usize, *d.get(8)? as usize, 9)
    };
    Credential::new(security, d.get(at..at + n)?, d.get(at + n..at + n + k)?)
}
impl Nwp {
    pub fn radio_request(&self) -> Request {
        self.radio.request
    }
    pub fn radio_service(&mut self, now_ns: u64, link: &Link) {
        if let Some(f) = link.exchange(self.radio.request) {
            self.radio_feedback(f);
        }
        if self.radio.scan_wanted && link.scan_request() {
            self.radio.scan_wanted = false;
        }
        if let Some(scan) = link.scan() {
            self.radio.scan = scan;
        }
        self.arm(now_ns);
    }
    pub fn radio_feedback(&mut self, f: Feedback) {
        if !self.radio.controlled || self.radio.bootstrap || f.epoch != self.radio.request.epoch {
            return;
        }
        self.radio.feedback = f;
        if f.state == State::Linked {
            self.radio.failed_event = false;
            if !self.radio.connected_event && self.net.role == 0 {
                self.send(Msg::new(0x0880, &self.radio_connection(0)));
                self.radio.connected_event = true;
            }
            if let Some(a) = f.address {
                let lan = Lan {
                    ip: a.ip,
                    mask: a.mask,
                    gateway: a.gateway,
                    dns: a.dns,
                };
                if !self.net.connected || self.net.lan != Some(lan) {
                    self.radio_acquired(a);
                }
            }
        } else if matches!(f.state, State::Idle | State::Failed) {
            if self.net.connected || f.state == State::Failed && !self.radio.failed_event {
                self.send(Msg::new(0x0881, &self.radio_connection(f.reason)));
                self.radio.failed_event = true;
            }
            self.net.connected = false;
            self.net.lan = None;
            self.radio.connected_event = false;
        }
    }
    fn radio_connection(&self, reason: u8) -> [u8; 40] {
        let mut c = [0; 40];
        if let Some(credential) = self.radio.current {
            c[0] = credential.ssid_len;
            c[1..1 + credential.ssid_len as usize].copy_from_slice(credential.ssid());
        }
        c[39] = reason;
        c
    }
    fn radio_acquired(&mut self, a: Address) {
        self.net.connected = true;
        self.net.lan = Some(Lan {
            ip: a.ip,
            mask: a.mask,
            gateway: a.gateway,
            dns: a.dns,
        });
        self.stats.connects += 1;
        let mut d = [0; 12];
        for (out, ip) in d.chunks_exact_mut(4).zip([a.ip, a.gateway, a.dns]) {
            out.copy_from_slice(&u32::from_be_bytes(ip).to_le_bytes());
        }
        self.send(Msg::new(0x1825, &d));
    }
    /// Called by the old model's auto/manual connect point. With no radio
    /// credentials it still uses the old host address and build-time network.
    pub(crate) fn radio_connect(&mut self) -> bool {
        if self.net.role == 2 {
            self.radio.controlled = true;
            let a = self.radio.ap;
            if Credential::new(
                a.credential.security,
                a.credential.ssid(),
                a.credential.key(),
            )
            .is_some()
            {
                self.radio.request(Action::AccessPoint(a));
            } else if a.credential.ssid_len == 0 && a.credential.key_len == 0 {
                // The first AP restart precedes all AP config. The firmware
                // requires an address before it will send that config. This
                // is module bootstrap only: no unsecured RF BSS is created.
                self.radio.request(Action::Stop);
                self.radio.bootstrap = true;
                self.radio_acquired(a.address);
            } else {
                self.radio.request(Action::Reject);
            }
            return true;
        }
        if let Some(c) = self.radio.current.or(self.radio.profile) {
            self.radio.controlled = true;
            self.radio.current = Some(c);
            self.radio.request(Action::Station {
                credential: c,
                address: self.radio.station_address,
            });
            return true;
        }
        self.radio.controlled
    }
    pub(crate) fn radio_command(&mut self, op: u16) -> bool {
        let d = &self.desc[..self.desc_len];
        let mut status = 0i16;
        match op {
            0x8c86 if d.first() == Some(&0x20) => {
                if d.get(2).is_some_and(|v| v & 1 != 0) {
                    self.radio.scan_wanted = true;
                }
                return false;
            }
            0x8c8c => {
                let first = d.first().copied().unwrap_or(0) as usize;
                let n = (d.get(1).copied().unwrap_or(0) as usize)
                    .min(30)
                    .min((self.radio.scan.count as usize).saturating_sub(first));
                let mut a = [0; 4 + 30 * 44];
                a[..2].copy_from_slice(&(n as u16).to_le_bytes());
                for i in 0..n {
                    a[4 + i * 44..4 + (i + 1) * 44]
                        .copy_from_slice(&self.radio.scan.entries[first + i]);
                }
                self.send(Msg::new(0x0c8c, &a[..4 + n * 44]));
                return true;
            }
            0x8c80 if d.len() >= 9 => {
                if let Some(c) = credential(d, false) {
                    self.radio.current = Some(c);
                    self.radio.controlled = true;
                } else {
                    self.radio.controlled = true;
                    self.radio.request(Action::Reject);
                    status = -22;
                }
                self.send(Msg::new(0x0c80, &status.to_le_bytes()));
                if status == 0 {
                    self.radio_connect();
                }
                return true;
            }
            0x8c83 if d.len() >= 12 && d[2] != 0 => {
                if let Some(c) = credential(d, true) {
                    self.radio.profile = Some(c);
                    self.radio.current = Some(c);
                    self.net.profile = true;
                } else {
                    self.radio.controlled = true;
                    self.radio.request(Action::Reject);
                    status = -22;
                }
            }
            0x8c85 => {
                self.radio.profile = None;
                self.net.profile = false;
            }
            0x8c81 if self.radio.controlled => {
                status = if self.net.connected { 0 } else { -2071 };
                self.send(Msg::new(0x0c81, &status.to_le_bytes()));
                if self.net.connected {
                    self.send(Msg::new(0x0881, &self.radio_connection(0)));
                }
                self.net.connected = false;
                self.net.lan = None;
                self.radio.current = None;
                self.radio.stop();
                return true;
            }
            0x8cb4 => {
                if d.first() == Some(&0) && self.net.role == 2 {
                    // AP→STA was untraced. Accept only explicit mode 0 and
                    // require a subsequent profile/connect for the join.
                    self.radio.current = None;
                    self.radio.stop();
                }
                return false;
            }
            0x8cb5 | 0x8432 | 0x9c0b => {
                let (Some(id), Some(opt), Some(n)) = (u16_at(d, 2), u16_at(d, 4), u16_at(d, 6))
                else {
                    return false;
                };
                let Some(v) = d.get(8..8 + n as usize) else {
                    return false;
                };
                let a = &mut self.radio.ap;
                match (op, id, opt) {
                    (0x8cb5, 0, 0) if (1..=32).contains(&v.len()) => {
                        a.credential.ssid.fill(0);
                        a.credential.ssid[..v.len()].copy_from_slice(v);
                        a.credential.ssid_len = v.len() as u8;
                    }
                    (0x8cb5, 0, 6) if v.len() == 1 => a.credential.security = v[0],
                    (0x8cb5, 0, 7) if v.len() <= 64 => {
                        a.credential.key.fill(0);
                        a.credential.key[..v.len()].copy_from_slice(v);
                        a.credential.key_len = v.len() as u8;
                    }
                    (0x8cb5, 0, 3) if v.len() == 1 => a.channel = v[0],
                    (0x8cb5, 0, 4) if v.len() == 1 => a.hidden = v[0] != 0,
                    (0x8cb5, 0, 19) if v.len() == 1 => a.max_stations = v[0],
                    (0x8cb5, 0, 26) if v.len() == 2 => a.aging = u16_at(v, 0).unwrap(),
                    // Country is deliberately retained from WIFK, not EU.
                    (0x8432, 7, 1) => self.radio.station_address = None,
                    (0x8432, 7, 4) => match address(v) {
                        Some(ip) => self.radio.station_address = Some(ip),
                        None => status = -22,
                    },
                    (0x8432, 8, 4) => match address(v) {
                        Some(ip) => a.address = ip,
                        None => status = -22,
                    },
                    (0x9c0b, 2, 0) if v.len() == 12 => {
                        a.lease = u32_at(v, 0).unwrap();
                        a.first = u32_at(v, 4).unwrap().to_be_bytes();
                        a.last = u32_at(v, 8).unwrap().to_be_bytes();
                    }
                    _ => return false,
                }
            }
            0x8caf if self.radio.controlled => {
                let mut a = [0; 76];
                a[12..14].copy_from_slice(&self.radio.feedback.rssi.to_le_bytes());
                a[14..16].copy_from_slice(&self.radio.feedback.rssi.to_le_bytes());
                self.send(Msg::new(0x0caf, &a));
                return true;
            }
            0x8433 if self.radio.controlled && u16_at(d, 2) == Some(3) => {
                let mut a = [0; 12];
                a[2] = 3;
                a[6] = 1;
                a[8] = self.radio.feedback.stations;
                self.send(Msg::new(0x0433, &a));
                return true;
            }
            0x8433 if self.radio.controlled && u16_at(d, 2) == Some(7) && self.net.connected => {
                let a = self.net.lan.unwrap_or_default();
                let mut out = [0; 24];
                out[2] = 7;
                out[4] = if self.radio.station_address.is_some() {
                    4
                } else {
                    1
                };
                out[6] = 16;
                for (v, ip) in out[8..]
                    .chunks_exact_mut(4)
                    .zip([a.ip, a.mask, a.gateway, a.dns])
                {
                    v.copy_from_slice(&u32::from_be_bytes(ip).to_le_bytes());
                }
                self.send(Msg::new(0x0433, &out));
                return true;
            }
            0x8473 => {
                self.radio.stop();
                return false;
            }
            _ => return false,
        }
        self.send(Msg::new(op & 0x7fff, &status.to_le_bytes()));
        true
    }
}
