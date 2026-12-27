//! Firmware supplicant station mode; the host never implements EAPOL or
//! derives a PMK. Saved bytes are exactly the firmware's wsec_pmk structure.
use crate::{
    Result,
    protocol::{Protocol, le16, le32, put32},
    sdio::Host,
};
use alloc::{format, string::String, vec::Vec};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Security {
    Open,
    Wpa2,
    Unsupported,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Network {
    pub ssid: Vec<u8>,
    pub bssid: [u8; 6],
    pub channel: u16,
    pub rssi: i16,
    pub security: Security,
}
#[derive(Clone)]
pub struct Credential {
    pub ssid: Vec<u8>,
    pub pmk: [u8; 68],
}
impl Credential {
    pub fn new(ssid: &[u8], passphrase: &[u8]) -> Result<Self> {
        if ssid.is_empty() || ssid.len() > 32 {
            return Err("wifi: SSID must be 1..32 bytes");
        }
        if !passphrase.is_empty()
            && (!(8..=63).contains(&passphrase.len())
                || !passphrase.iter().all(|b| (0x20..=0x7e).contains(b)))
        {
            return Err("wifi: passphrase must be 8..63 ASCII characters");
        }
        let mut pmk = [0; 68];
        pmk[..2].copy_from_slice(&(passphrase.len() as u16).to_le_bytes());
        // WSEC_PASSPHRASE: firmware, not the host, derives the key.
        pmk[2] = 1;
        pmk[4..4 + passphrase.len()].copy_from_slice(passphrase);
        Ok(Self {
            ssid: ssid.to_vec(),
            pmk,
        })
    }
    pub fn secure(&self) -> bool {
        self.pmk[0] != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Idle,
    Joining,
    Linked,
    Lost,
    Failed,
}
/// How long a join may take before it is retried. The firmware derives
/// the key from the passphrase itself, slowly: the first join on board 2
/// took 24 s, past the 20 s this used to be, and the retry it caused
/// (a second SET_SSID while the link was coming up) made the firmware drop
/// the new link and abort authentication twice before it settled.
const JOIN_MS: u64 = 45_000;
/// After a join the firmware reports as failed: the first retry soon, the
/// rest after RETRY_MS. On board 2 nearly every first join after a restart
/// failed within 3 s - authentication timed out, the access point never
/// answering - and the retry linked in about 3 s. The cause is not known:
/// a 2 s pause after the radio came up made two of three first joins
/// work, so the AP keeping the last session's association (a restart sends
/// no deauthentication) is as likely as the radio being too fresh. Either
/// way a second attempt a second later links, where waiting the full ten
/// seconds left the console offline for 13 s after every restart.
const FIRST_RETRY_MS: u64 = 1_000;
const RETRY_MS: u64 = 10_000;
/// A SET_SSID that ends WLC_E_STATUS_NO_NETWORKS (3) heard no access point
/// for the SSID in the firmware's own join scan; it sent no authentication
/// frame, so there is nothing at the AP to rate-limit and the ten-second
/// back-off only adds latency. On board 2 every link loss on 8 November was
/// beacon loss followed by 30-37 s in which the home AP was not heard at
/// all, and the 10 s pace relinked 3-10 s after it came back: 39-40 s each
/// time. While the network is missing the join is retried after this much,
/// and since each attempt is itself a ~1.7 s scan the AP is found within
/// about two seconds of returning.
const ABSENT_RETRY_MS: u64 = 250;
/// How long the fast pace lasts. A network that stays missing longer than
/// any AP restart seen (a console taken away from home) falls back to
/// RETRY_MS instead of keeping the radio scanning back to back for good.
const ABSENT_FAST_MS: u64 = 120_000;
/// WLC_E_STATUS_NO_NETWORKS, from the event status codes in Infineon's
/// Apache-2.0 WHD (whd_events.h): 0 success, 1 fail, 2 timeout, 3 no
/// networks, 4 abort, 5 no ack, 6 unsolicited.
const STATUS_NO_NETWORKS: u32 = 3;

pub struct Station<H> {
    pub protocol: Protocol<H>,
    pub networks: Vec<Network>,
    pub state: State,
    pub scanning: bool,
    pub mac: [u8; 6],
    pub last_reason: u32,
    /// The last few firmware events as (kind, status, reason, flags, ms),
    /// oldest first, for the log when a join fails or a link drops: the
    /// state alone does not say why.
    pub recent: Vec<(u32, u32, u32, u32, u32)>,
    saved: Option<Credential>,
    retry_at: u64,
    /// Joins failed in a row since the last link: picks the retry delay.
    failed_joins: u32,
    /// When the saved network was first not heard in this run of failed
    /// joins (see ABSENT_RETRY_MS); None while it is being heard.
    absent_since: Option<u64>,
    /// A scan started because the network went missing, so its result is
    /// reported in `notes` rather than only replacing the Settings list.
    absent_scan: bool,
    /// One-line findings for the log (the crate has no console of its own);
    /// the kernel drains and prints them.
    pub notes: Vec<String>,
    join_deadline: u64,
    scan_deadline: u64,
    power_save: bool, #[cfg(feature = "cr4")] pub host: Option<crate::hostsup::Supplicant>, #[cfg(feature = "cr4")] host_pending: Option<crate::hostsup::Reply>, #[cfg(feature = "cr4")] seeded: bool,
    /// A network manager may own retry/scan ordering. Direct callers,
    /// including a future guest WLAN menu, retain single-network retries.
    pub automatic_retry: bool,
    pub ap: bool,
}
impl<H: Host> Station<H> {
    pub fn new(mut protocol: Protocol<H>, country: [u8; 2], clm: Option<&[u8]>) -> Result<Self> {
        if !country.iter().all(u8::is_ascii_uppercase) {
            return Err("wifi: two-letter country required");
        }
        if let Some(blob) = clm {
            protocol.clm(blob)?;
        }
        let mut c = [0; 12];
        c[..2].copy_from_slice(&country);
        c[4..8].copy_from_slice(&(-1i32).to_le_bytes());
        c[8..10].copy_from_slice(&country);
        protocol.set_var("country", &c)?;
        protocol.set_var("bus:txglom", &0u32.to_le_bytes())?;
        #[cfg(feature = "cr4")] let host = protocol.set_var("bsscfg:sup_wpa", &[0; 8]).is_err(); #[cfg(not(feature = "cr4"))] protocol.set_var("bsscfg:sup_wpa", &[0, 0, 0, 0, 0, 0, 0, 0])?;
        protocol.set_u32(20, 1)?; // infrastructure
        protocol.set_u32(86, 0)?; // power management off during bring-up
        let mut mask = [0; 32];
        // 1, 3 and 7 (join, authentication, association) only feed
        // `recent`: on the board they are what says why a join failed.
        // 19 (roam) likewise: the firmware re-associates on its own, and
        // the Pi 400's host supplicant must then start a new handshake.
        for e in [0, 1, 3, 5, 6, 7, 11, 12, 16, 19, 26, 46] {
            mask[e / 8] |= 1 << (e % 8);
        }
        protocol.set_var("event_msgs", &mask)?;
        // Roaming off, in a house with one access point.
        //
        // Nothing here set any roaming iovar, so the firmware's own
        // defaults applied: roam on, with RSSI thresholds meant for a
        // building full of access points. On 16 Nov the Pi 400
        // re-associated ten times in six minutes - 07:41:13, 07:41:51,
        // 07:42:06, 07:42:42, 07:42:58, 07:43:36, 07:43:48, 07:45:14,
        // 07:45:50, 07:47:08 - each one a firmware roam followed by a full
        // 4-way handshake. There is one access point in the house, so
        // every one of those lost the link and re-keyed it to arrive back
        // where it started. The signal was already ruled out as the
        // cause (WIFI-HANDOVER.md), and board 2 on the same access point
        // did not drop at those times, which agrees.
        //
        // Why off rather than tuned: roam_trigger and roam_delta only
        // choose when to leave an access point for a better one, and with
        // a single access point there is no better one to go to. A console
        // sits in a room. If a house with two access points turns up, this
        // becomes a setting; today a setting would be a knob nobody has a
        // reason to turn.
        //
        // Not fatal: a firmware without the iovar must not stop the
        // network from coming up, since the result of failing is only the
        // old behaviour. It is said in the notes instead, because a board
        // that is still roaming needs to say why.
        let roam = protocol.set_var("roam_off", &1u32.to_le_bytes()).is_err();
        let mac = protocol.get_var("cur_etheraddr", 32)?;
        let mac: [u8; 6] = mac.get(..6).ok_or("wifi: missing MAC")?.try_into().unwrap();
        if mac[0] & 1 != 0 || mac == [0; 6] {
            return Err("wifi: invalid MAC");
        }
        protocol.ioctl(2, true, &[], 0)?; // WLC_UP
        Ok(Self {
            protocol,
            networks: Vec::new(),
            state: State::Idle,
            scanning: false,
            mac,
            last_reason: 0,
            recent: Vec::new(),
            saved: None,
            retry_at: 0,
            failed_joins: 0,
            absent_since: None,
            absent_scan: false,
            notes: if roam {
                alloc::vec![String::from("wifi: this firmware kept roaming (roam_off refused)")]
            } else {
                Vec::new()
            },
            join_deadline: 0,
            scan_deadline: 0,
            power_save: false, #[cfg(feature = "cr4")] host: host.then(|| crate::hostsup::Supplicant::new(mac, [0; 32])), #[cfg(feature = "cr4")] host_pending: None, #[cfg(feature = "cr4")] seeded: false,
            automatic_retry: true,
            ap: false,
        })
    }
    /// WLC_SET_PM=86, PM1=1 (PS-Poll), NO_POWERSAVE=0, from
    /// Infineon's public WHD types/API documentation (Apache-2.0).
    /// Keep scans and joins awake; firmware rejection must not change our
    /// remembered mode or tear down an otherwise working association.
    pub fn set_power_save(&mut self, on: bool) -> Result<()> {
        if self.power_save != on {
            self.protocol.set_u32(86, on as u32)?;
            self.power_save = on;
        }
        Ok(())
    }
    pub fn scan(&mut self) -> Result<()> {
        if self.scanning { return Ok(()); }
        self.set_power_save(false)?;
        // Legacy scan + WLC_SCAN_RESULTS avoids firmware-dependent escan
        // structures. Passive scan obeys the selected country's channel map.
        let mut b = [0; 64];
        b[36..42].fill(0xff);
        b[42] = 2;
        b[43] = 1;
        b[44..60].fill(0xff);
        self.protocol.ioctl(50, true, &b, b.len())?;
        self.networks.clear();
        self.scanning = true;
        self.scan_deadline = self.protocol.now_ms() + 15000;
        Ok(())
    }
    pub fn join(&mut self, cred: Credential) -> Result<()> {
        self.set_power_save(false)?;
        if self.scanning {
            return Err("wifi: wait for scan to finish");
        }
        self.disconnect()?;
        self.begin_join(&cred)?;
        self.saved = Some(cred);
        Ok(())
    }
    fn begin_join(&mut self, cred: &Credential) -> Result<()> {
        self.state = State::Joining;
        // Set first: if an ioctl below fails, the stale deadline from an
        // earlier join must not turn this one into Failed at the next poll
        // (as on the board, where a rejected ioctl showed only as an
        // immediate "Failed (reason 0)").
        self.join_deadline = self.protocol.now_ms() + JOIN_MS;
        // A previously joined secured BSS must not leave keys behind when
        // switching to open. Each join installs the complete security state.
        self.protocol.set_u32(22, 0)?;
        self.protocol
            .set_u32(134, if cred.secure() { 4 } else { 0 })?; // AES only
        self.protocol
            .set_u32(165, if cred.secure() { 0x80 } else { 0 })?; // WPA2-PSK
        let mut supp = [0; 8];
        supp[4] = cred.secure() as u8;
        #[cfg(feature = "cr4")] if self.host.is_some() { return self.join_host(cred); } self.protocol.set_var("bsscfg:sup_wpa", &supp)?;
        if cred.secure() {
            // Follow the access point's EAPOL version (-1), as Infineon's
            // WHD does. This was "sup_wpa2_eaps", which no firmware has: the
            // board's answered BCME_UNSUPPORTED and the join never started.
            self.protocol
                .set_var("sup_wpa2_eapver", &(-1i32).to_le_bytes())?;
            self.protocol.ioctl(268, true, &cred.pmk, cred.pmk.len())?;
        }
        let mut ssid = [0; 36];
        put32(&mut ssid, 0, cred.ssid.len() as u32);
        ssid[4..4 + cred.ssid.len()].copy_from_slice(&cred.ssid);
        self.protocol.ioctl(26, true, &ssid, ssid.len())?;
        Ok(())
    }
    /// The BSSID and channel of the current association, for the log when a
    /// join links: whether the AP moved channel between drops says whether
    /// a drop was the AP restarting its radio. WLC_GET_BSSID (23) and
    /// WLC_GET_CHANNEL (29, a channel_info_t of three little-endian i32s:
    /// hardware, target and scan channel) are as Infineon's Apache-2.0 WHD
    /// numbers and lays them out (whd_types.h).
    pub fn link_info(&mut self) -> Result<([u8; 6], u32)> {
        let b = self.protocol.ioctl(23, false, &[], 6)?;
        let bssid: [u8; 6] = b.get(..6).ok_or("wifi: short BSSID")?.try_into().unwrap();
        let c = self.protocol.ioctl(29, false, &[], 12)?;
        Ok((bssid, le32(&c, 0)?))
    }
    fn linked(&mut self) {
        self.state = State::Linked;
        self.failed_joins = 0;
        if let Some(since) = self.absent_since.take() {
            let s = self.protocol.now_ms().saturating_sub(since);
            self.notes.push(format!(
                "saved network heard again: linked {}.{} s after the first miss",
                s / 1000,
                s % 1000 / 100
            ));
        }
    }
    /// Whether joins are failing because the saved network is not heard:
    /// the kernel logs the first miss of a run in full and summarises the
    /// rest, which come four a second.
    pub fn missing(&self) -> bool {
        self.absent_since.is_some()
    }
    pub fn current_ssid(&self) -> Option<&[u8]> {
        self.saved.as_ref().map(|c| c.ssid.as_slice())
    }
    /// Leave the BSS before replacing keys or resetting the chip. The
    /// firmware's link-down and any old keyed/failure events belong to
    /// that association, never to the next SET_SSID.
    pub fn disconnect(&mut self) -> Result<()> {
        self.saved = None;
        self.state = State::Idle;
        self.scanning = false;
        self.protocol.ioctl(52, true, &[], 0)?;
        for _ in 0..64 {
            let more = self.protocol.poll()?;
            while self.protocol.event().is_some() {}
            while self.protocol.receive_ethernet().is_some() {}
            if !more { return Ok(()); }
        }
        Err("wifi: disconnect receive queue busy")
    }
    pub fn forget(&mut self) -> Result<()> {
        self.disconnect()?;
        self.protocol.set_u32(134, 0)?;
        self.protocol.set_u32(165, 0)?;
        #[cfg(feature = "cr4")] if self.host.is_some() { return Ok(()); } self.protocol.set_var("bsscfg:sup_wpa", &[0; 8])
    }
    pub fn poll(&mut self) -> Result<()> {
        // Bounded work so DHCP and Settings keep getting CPU during RX load.
        for _ in 0..16 {
            if !self.protocol.poll()? {
                break;
            }
        }
        while let Some(e) = self.protocol.event() {
            // AP association/deauthentication is a client's lifecycle,
            // never a station link loss or a completed station handshake.
            if e.interface != 0 { continue; }
            self.last_reason = e.reason;
            if self.recent.len() == 8 {
                self.recent.remove(0);
            }
            let at = self.protocol.now_ms() as u32;
            self.recent.push((e.kind, e.status, e.reason, e.flags as u32, at));
            // The firmware roaming by itself (status 0: it re-associated,
            // even back to the same access point; reason 1 low signal, 4
            // beacons lost): every one of the Pi 400's drops began with
            // one, and nothing else in the log said so.
            if e.kind == 19 {
                self.notes.push(format!("firmware roam: status {} reason {}", e.status, e.reason));
            }
            match e.kind {
                26 if self.scanning => {
                    self.scanning = false;
                    if e.status == 0 {
                        let mut b = [0; 4];
                        put32(&mut b, 0, 7900);
                        let results = self.protocol.ioctl(51, false, &b, 7900)?;
                        self.networks = scan_results(&results)?;
                    }
                    if core::mem::take(&mut self.absent_scan) {
                        let ours = self.saved.as_ref().and_then(|c| self.networks.iter().find(|n| n.ssid == c.ssid));
                        self.notes.push(match ours {
                            Some(n) => format!(
                                "saved network missing from the join scan, but this scan heard it on channel {} at {} dBm ({} networks)",
                                n.channel, n.rssi, self.networks.len()
                            ),
                            None => format!(
                                "saved network not heard: scan status {}, {} other networks heard",
                                e.status,
                                self.networks.len()
                            ),
                        });
                    }
                }
                // SET_SSID success alone is not link-up; firmware's PSK
                // supplicant must finish before data is exposed to smoltcp.
                0 if e.status == STATUS_NO_NETWORKS && self.state == State::Joining => {
                    self.state = State::Failed;
                    let now = self.protocol.now_ms();
                    let since = *self.absent_since.get_or_insert(now);
                    if since == now && self.automatic_retry {
                        // Once per outage, a scan of every channel says
                        // whether the AP is off the air (neighbours heard,
                        // ours not) or our radio hears nothing at all: on
                        // the board the join's NO_NETWORKS cannot tell
                        // those apart. The retry waits for it to finish.
                        self.scan()?;
                        self.absent_scan = true;
                    }
                    let fast = now - since < ABSENT_FAST_MS;
                    self.retry_at = now + if fast { ABSENT_RETRY_MS } else { RETRY_MS };
                }
                0 if e.status != 0 && self.state == State::Joining => {
                    self.state = State::Failed;
                    self.absent_since = None;
                    let wait = if self.failed_joins == 0 { FIRST_RETRY_MS } else { RETRY_MS };
                    self.failed_joins += 1;
                    self.retry_at = self.protocol.now_ms() + wait;
                }
                16 if e.flags & 1 != 0 => {
                    // Every association, the firmware's own roams too,
                    // starts the host supplicant afresh (hostsup.rs,
                    // `associated`), and a reply still waiting belongs to
                    // the last one.
                    #[cfg(feature = "cr4")]
                    if let Some(h) = self.host.as_mut() {
                        h.associated();
                        self.host_pending = None;
                    }
                    if self.saved.as_ref().is_some_and(|c| !c.secure())
                        && self.state == State::Joining
                    {
                        self.linked();
                    }
                }
                // Keyed after the deadline still counts: re-joining a link
                // that is just coming up makes the firmware drop it.
                46 if e.status == 6 && matches!(self.state, State::Joining | State::Failed) => {
                    self.linked();
                }
                46 if e.status != 6 && self.state == State::Joining => {
                    // Other supplicant states include progress. Timeout, not
                    // the first intermediate state, decides failure.
                }
                5 | 6 | 11 | 12 | 16 if self.saved.is_some() => {
                    self.state = State::Lost;
                    self.retry_at = self.protocol.now_ms() + 3000;
                }
                _ => {}
            }
        }
        // EAPOL frames after the events read with them: a re-association's
        // link-up resets the host supplicant (above), and the AP's first
        // message of the new handshake, read in the same batch, must meet
        // the reset supplicant rather than the old association's.
        #[cfg(feature = "cr4")]
        self.host_poll()?;
        let now = self.protocol.now_ms();
        if self.scanning && now >= self.scan_deadline {
            self.scanning = false;
            return Err("wifi: scan timeout");
        }
        if self.state == State::Joining && now >= self.join_deadline {
            self.state = State::Failed;
            self.retry_at = now + RETRY_MS;
        }
        if matches!(self.state, State::Lost | State::Failed)
            && self.automatic_retry
            && now >= self.retry_at
            && !self.scanning
            && let Some(cred) = self.saved.clone()
        {
            self.join(cred)?;
        }
        Ok(())
    }
}

pub fn scan_results(b: &[u8]) -> Result<Vec<Network>> {
    let length = le32(b, 0)? as usize;
    if length < 12 || length > b.len() || le32(b, 4)? != 109 {
        return Err("wifi: unsupported scan results");
    }
    let count = le32(b, 8)? as usize;
    if count > 128 {
        return Err("wifi: too many scan records");
    }
    let mut at = 12;
    let mut out: Vec<Network> = Vec::new();
    for _ in 0..count {
        let r = b.get(at..length).ok_or("wifi: truncated scan record")?;
        let len = le32(r, 4)? as usize;
        if len < 126 || len > r.len() || le32(r, 0)? != 109 {
            return Err("wifi: invalid BSS record");
        }
        let r = &r[..len];
        let n = r[18] as usize;
        if n > 32 {
            return Err("wifi: invalid scan SSID");
        }
        let ie_at = le16(r, 116)? as usize;
        let ie_len = le32(r, 120)? as usize;
        let ies = r
            .get(ie_at..ie_at.checked_add(ie_len).ok_or("wifi: IE overflow")?)
            .ok_or("wifi: truncated IEs")?;
        let privacy = le16(r, 16)? & 0x10 != 0;
        let security = if !privacy {
            Security::Open
        } else if rsn_psk_aes(ies) {
            Security::Wpa2
        } else {
            Security::Unsupported
        };
        if n > 0 {
            let network = Network {
                ssid: r[19..19 + n].to_vec(),
                bssid: r[8..14].try_into().unwrap(),
                channel: le16(r, 72)? & 0xff,
                rssi: le16(r, 78)? as i16,
                security,
            };
            if let Some(old) = out
                .iter_mut()
                .find(|o| o.ssid == network.ssid && o.security == network.security)
            {
                if network.rssi > old.rssi {
                    *old = network;
                }
            } else if out.len() < 32 {
                out.push(network);
            }
        }
        at += len;
    }
    out.sort_by_key(|a| core::cmp::Reverse(a.rssi));
    Ok(out)
}
/// Whether an access point's IEs offer WPA2-PSK with AES (CCMP). Never an
/// error: the IEs are whatever a neighbour broadcasts, and one malformed
/// or merely short RSN IE used to fail the whole scan - every network
/// lost, and the radio reset by the kernel - whenever it was in range
/// (core review N6). A spec-legal RSN IE may also stop after the group
/// cipher, with the pairwise and AKM lists left to their defaults; that
/// is not a form this console joins, so it is "unsupported" here, as is
/// anything that does not parse.
fn rsn_psk_aes(mut ies: &[u8]) -> bool {
    while ies.len() >= 2 {
        let n = ies[1] as usize;
        let Some(v) = ies.get(2..2 + n) else { return false };
        if ies[0] == 48 {
            return rsn_body_psk_aes(v).unwrap_or(false);
        }
        ies = &ies[2 + n..];
    }
    false
}
fn rsn_body_psk_aes(v: &[u8]) -> Option<bool> {
    let u16_at = |at: usize| v.get(at..at + 2).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize);
    if u16_at(0)? != 1 || v.get(2..6) != Some(&[0, 15, 172, 4]) {
        return Some(false);
    }
    let pairs = u16_at(6)?;
    let end = 8usize.checked_add(pairs.checked_mul(4)?)?;
    let pair = v.get(8..end)?.as_chunks::<4>().0.contains(&[0, 15, 172, 4]);
    let auths = u16_at(end)?;
    let from = end.checked_add(2)?;
    let auth = v.get(from..from.checked_add(auths.checked_mul(4)?)?)?.as_chunks::<4>().0.contains(&[0, 15, 172, 2]);
    Some(pair && auth)
}

// Firmware without a supplicant (the Pi 400's CYW43456, hostsup.rs): when
// `new` finds `bsscfg:sup_wpa` refused, the host runs the handshake. The
// join is the firmware-supplicant one up to the cipher and AKM settings
// (begin_join), then the RSN element goes to the firmware as "wpaie" for
// its association request instead of a passphrase as wsec_pmk, and the
// link counts as up when the 4-way handshake has installed the keys,
// where the CYW43436 reports its own handshake with event 46.
#[cfg(feature = "cr4")]
impl<H: Host> Station<H> {
    /// Secret randomness for the handshake's nonces. The kernel gives it
    /// once, after `new`; until then a host-supplicant join is refused.
    pub fn seed(&mut self, seed: [u8; 32]) {
        if let Some(h) = self.host.as_mut() {
            *h = crate::hostsup::Supplicant::new(self.mac, seed);
            self.seeded = true;
        }
    }
    fn join_host(&mut self, cred: &Credential) -> Result<()> {
        if cred.secure() {
            if !self.seeded {
                return Err("wifi: host supplicant has no random seed");
            }
            let n = u16::from_le_bytes([cred.pmk[0], cred.pmk[1]]) as usize;
            self.host.as_mut().unwrap().start(&cred.ssid, &cred.pmk[4..4 + n]);
            self.protocol.set_var("wpaie", &crate::hostsup::RSN_IE)?;
        }
        let mut ssid = [0; 36];
        put32(&mut ssid, 0, cred.ssid.len() as u32);
        ssid[4..4 + cred.ssid.len()].copy_from_slice(&cred.ssid);
        self.protocol.ioctl(26, true, &ssid, ssid.len())?;
        Ok(())
    }
    /// Answer whatever EAPOL-Key frames have arrived. A reply waits for
    /// transmit credit rather than fail the poll (a failed poll resets the
    /// radio); its keys are installed only after it has gone, with a pause
    /// so the firmware has sent message 4 before the pairwise key exists
    /// and could encrypt it.
    fn host_poll(&mut self) -> Result<()> {
        loop {
            let Some(sup) = self.host.as_mut() else { return Ok(()) };
            if self.host_pending.is_none() {
                let Some(frame) = self.protocol.take_eapol() else { return Ok(()) };
                let reply = sup.receive(&frame);
                if reply.frame.is_none() {
                    // A frame answered is not logged: on the board the
                    // firmware roams every minute or so, each roam a new
                    // handshake, and its "handshake done" line says enough.
                    let l = sup.last;
                    self.notes.push(format!(
                        "EAPOL {} dropped: {} (info {:#06x}, replay {}, ours {:?})",
                        l.msg, sup.last_refusal, l.info, l.replay, l.ours
                    ));
                    continue;
                }
                self.host_pending = Some(reply);
            }
            if !self.protocol.can_send() {
                return Ok(());
            }
            let ap = sup.ap;
            let reply = self.host_pending.take().unwrap();
            self.protocol.send_ethernet_on(0, reply.frame.as_ref().unwrap())?;
            if !reply.keys.is_empty() {
                self.protocol.chip.bus.host.delay_ms(50);
            }
            for k in &reply.keys {
                self.protocol.set_var("wsec_key", &k.encode(ap))?;
            }
            if reply.done {
                // Also after a re-association the firmware made by itself
                // or a PTK rekey, while the state stays Linked.
                self.notes.push(format!("4-way handshake done; {} keys installed", reply.keys.len()));
                if matches!(self.state, State::Joining | State::Failed) {
                    self.linked();
                }
            } else if !reply.keys.is_empty() {
                self.notes.push("group key renewed".into());
            }
        }
    }
}
