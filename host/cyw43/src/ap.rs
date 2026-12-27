//! Recovery BSS alongside the station, using the firmware's WPA2
//! authenticator. Broadcom WLC/BCDC structures follow our station path
//! and 9front ether4330.c conventions; no Linux driver source.
use crate::{
    Result,
    protocol::{put32, Protocol},
    sdio::Host,
    station::{Credential, Station},
};

pub fn name(mac: [u8; 6]) -> alloc::string::String {
    alloc::format!("IcomHV-{:02X}{:02X}", mac[4], mac[5])
}
pub fn mac(mut station: [u8; 6]) -> [u8; 6] {
    station[0] |= 2;
    station[5] ^= 0x80;
    station
}

impl<H: Host> Station<H> {
    /// Called once before any join. Firmware STA+AP mode permits passive
    /// scans and a station handshake while the recovery BSS stays reachable.
    pub fn enable_apsta(&mut self) -> Result<()> {
        self.protocol.ioctl(3, true, &[], 0)?; // WLC_DOWN
        self.protocol.set_var("apsta", &1u32.to_le_bytes())?;
        self.protocol.ioctl(2, true, &[], 0)?; // WLC_UP
        Ok(())
    }
    pub fn country(&mut self, country: [u8; 2]) -> Result<()> {
        if !country.iter().all(u8::is_ascii_uppercase) {
            return Err("wifi: invalid country");
        }
        let mut b = [0; 12];
        b[..2].copy_from_slice(&country);
        b[4..8].copy_from_slice(&(-1i32).to_le_bytes());
        b[8..10].copy_from_slice(&country);
        self.protocol.set_var("country", &b)
    }
    pub fn start_ap(&mut self, key: &[u8]) -> Result<()> {
        let credential = Credential::new(name(self.mac).as_bytes(), key)?;
        if !credential.secure() {
            return Err("wifi: AP requires WPA2");
        }
        let p = &mut self.protocol;
        // Configuring BSS 1's SSID creates its AP interface in STA+AP
        // firmware. Keep it down until every security setting succeeds.
        let mut ssid = [0; 36];
        put32(&mut ssid, 0, credential.ssid.len() as u32);
        ssid[4..4 + credential.ssid.len()].copy_from_slice(&credential.ssid);
        p.set_bss("ssid", 1, &ssid)?;
        p.set_var_on(1, "cur_etheraddr", &mac(self.mac))?;
        p.set_bss("auth", 1, &0u32.to_le_bytes())?; // open 802.11 auth, WPA2 follows
        p.set_bss("wsec", 1, &4u32.to_le_bytes())?; // CCMP only
        p.set_bss("wpa_auth", 1, &0x80u32.to_le_bytes())?; // WPA2 PSK only
        p.ioctl_on(1, 268, true, &credential.pmk, credential.pmk.len())?;
        // Channel 1 is non-DFS, allowed by the configured country. The
        // firmware follows a station's channel when it associates.
        p.ioctl_on(1, 30, true, &1u32.to_le_bytes(), 4)?;
        let mut bss = [0; 8];
        put32(&mut bss, 0, 1);
        put32(&mut bss, 4, 1);
        if let Err(e) = p.set_var("bss", &bss) {
            put32(&mut bss, 4, 0);
            let _ = p.set_var("bss", &bss);
            return Err(e);
        }
        self.ap = true;
        p.select_interface(1);
        Ok(())
    }
    pub fn stop_ap(&mut self) -> Result<()> {
        if self.ap {
            let mut bss = [0; 8];
            put32(&mut bss, 0, 1);
            self.protocol.set_var("bss", &bss)?;
            self.ap = false;
        }
        self.protocol.select_interface(0);
        Ok(())
    }
    pub fn rssi(&mut self) -> Result<i32> {
        let b = self.protocol.ioctl(127, false, &[], 12)?;
        Ok(crate::protocol::le32(&b, 0)? as i32)
    }
}

use alloc::vec::Vec;

/// The firmware command boundary also used by the behavioural test firmware.
pub trait Control {
    fn ioctl(&mut self, command: u32, set: bool, data: &[u8], size: usize) -> Result<Vec<u8>>;
    fn var(&mut self, name: &str, data: &[u8]) -> Result<()>;
    fn u32(&mut self, command: u32, value: u32) -> Result<()> {
        self.ioctl(command, true, &value.to_le_bytes(), 4)
            .map(|_| ())
    }
}
impl<H: Host> Control for Protocol<H> {
    fn ioctl(&mut self, command: u32, set: bool, data: &[u8], size: usize) -> Result<Vec<u8>> {
        Protocol::ioctl(self, command, set, data, size)
    }
    fn var(&mut self, name: &str, data: &[u8]) -> Result<()> {
        self.set_var(name, data)
    }
}
pub struct Config<'a> {
    pub credential: &'a Credential,
    pub channel: u8,
    pub hidden: bool,
    pub max_stations: u8,
}
#[derive(Default)]
pub struct AccessPoint {
    running: bool,
}
impl AccessPoint {
    pub const fn new() -> Self {
        Self { running: false }
    }
    pub fn running(&self) -> bool {
        self.running
    }
    pub fn start(&mut self, p: &mut impl Control, c: Config<'_>) -> Result<()> {
        // Channel is a 20 MHz 2.4 GHz control channel. GB's channel map is
        // installed at Station::new; firmware remains the regulatory arbiter.
        if !c.credential.secure()
            || !(1..=13).contains(&c.channel)
            || !(1..=10).contains(&c.max_stations)
        {
            return Err("wifi-radio: AP requires WPA2, channel 1..13, max stations 1..10");
        }
        self.running = true; // partial setup must also be unwound
        let result = (|| {
            p.ioctl(3, true, &[], 0)?; // WLC_DOWN before changing role
            p.var("mpc", &0u32.to_le_bytes())?;
            p.var("apsta", &0u32.to_le_bytes())?;
            p.var("bsscfg:sup_wpa", &[0; 8])?;
            p.u32(20, 1)?; // infrastructure BSS
            p.u32(118, 1)?; // WLC_SET_AP
            p.u32(30, c.channel as u32)?;
            p.u32(22, 0)?; // open-system authentication; WPA2 below
            p.u32(134, 4)?; // AES CCMP
            p.u32(165, 0x80)?; // WPA2 PSK
            p.u32(68, c.hidden as u32)?; // WLC_SET_CLOSED (67 is GET)
            p.var("maxassoc", &(c.max_stations as u32).to_le_bytes())?;
            p.ioctl(2, true, &[], 0)?;
            p.ioctl(268, true, &c.credential.pmk, 68)?;
            let mut ssid = [0; 36];
            ssid[..4].copy_from_slice(&(c.credential.ssid.len() as u32).to_le_bytes());
            ssid[4..4 + c.credential.ssid.len()].copy_from_slice(&c.credential.ssid);
            p.ioctl(26, true, &ssid, 36)?;
            Ok(())
        })();
        if result.is_err() {
            let _ = self.stop(p);
        } else {
            self.running = true;
        }
        result
    }
    pub fn stop(&mut self, p: &mut impl Control) -> Result<()> {
        p.ioctl(3, true, &[], 0)?;
        p.u32(118, 0)?;
        p.u32(134, 0)?;
        p.u32(165, 0)?;
        p.u32(68, 0)?;
        p.var("mpc", &1u32.to_le_bytes())?;
        p.ioctl(2, true, &[], 0)?;
        self.running = false;
        Ok(())
    }
}
