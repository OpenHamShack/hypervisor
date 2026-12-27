//! What the Wi-Fi on core 3 is given (the `wifi` feature): the chip's
//! firmware, NVRAM and regulatory (CLM) blob, and the network to join,
//! all from the image's payload records (tools/pack_image.py --wifi,
//! notes/wifi.md), handed over by hv on core 0 while it reads the records,
//! before core 3 starts.
//!
//! WIFK seeds the built-in first network. The picker and picked radios
//! share the copy-on-write `radios/wifi.lst` configuration; see
//! wifi_config.rs and wifi_manager.rs. Firmware still rides in the image.
//!
//! **Never printed.** The SSID and passphrase are read here and passed to
//! the driver, and nothing logs either: the log goes over the network
//! (`read log`) and into serial captures that are kept.
//!
//! The records:
//!
//! - `WIFF` the firmware image (brcmfmac43456-sdio.bin), `WIFN` its NVRAM
//!   text (.txt), `WIFC` the CLM blob (.clm_blob): bytes as the files;
//!   the Pi 400's CYW43456 (chip 0x4345 revision 9);
//! - `W55F`, `W55N`, `W55C` the same three for the Pi 4 Model B's CYW43455
//!   (revision 6: cyfmac43455-sdio.bin, brcmfmac43455-sdio.txt,
//!   cyfmac43455-sdio.clm_blob). One image carries both sets and the chip
//!   revision read at bring-up picks one, so the same image runs on either
//!   Pi. The 43456's records keep their old tags, so an image packed
//!   before the second set existed still works on a Pi 400, and the 43456
//!   path is unchanged;
//! - `WIFK` the network: two ASCII uppercase letters of country, the
//!   SSID's length (1-32) and bytes, the passphrase's length (8-63, or 0
//!   for an open network) and bytes, nothing after;
//! - `WIFA` an optional recovery AP key, 8-63 printable ASCII bytes.
// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#![allow(clippy::deref_addrof)]

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// The network to join, as WIFK carries it.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Network {
    pub country: [u8; 2],
    pub ssid: &'static [u8],
    pub passphrase: &'static [u8],
}
impl core::fmt::Debug for Network {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Network").field("country", &self.country).field("ssid", &self.ssid).finish_non_exhaustive()
    }
}
/// Public recovery default; override with WIFA or the card's wifi ap-key.
pub const DEFAULT_AP_KEY: &[u8] = b"icom-hv-setup";

/// One chip's firmware, NVRAM and CLM blob.
#[derive(Clone, Copy, Debug)]
pub struct Set {
    pub firmware: &'static [u8],
    pub nvram: &'static [u8],
    pub clm: &'static [u8],
}

impl Set {
    const NONE: Set = Set { firmware: &[], nvram: &[], clm: &[] };

    fn complete(&self) -> bool {
        !self.firmware.is_empty() && !self.nvram.is_empty() && !self.clm.is_empty()
    }
}

/// Which chip a bring-up found (from cyw43's chip ID and revision).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The Pi 400's CYW43456: WIFF, WIFN, WIFC.
    Cyw43456,
    /// The Pi 4 Model B's CYW43455: W55F, W55N, W55C.
    Cyw43455,
}

/// Everything the records gave; empty slices for what did not come.
/// `firmware`, `nvram` and `clm` are the CYW43456's, under the names they
/// had before there were two sets.
#[derive(Clone, Copy)]
pub struct Given {
    pub firmware: &'static [u8],
    pub nvram: &'static [u8],
    pub clm: &'static [u8],
    pub cyw43455: Set,
    pub network: Option<Network>,
    pub ap_key: &'static [u8],
}

impl Given {
    const NONE: Given = Given { firmware: &[], nvram: &[], clm: &[], cyw43455: Set::NONE, network: None, ap_key: DEFAULT_AP_KEY };

    /// What is missing for a bring-up on any chip, or None if nothing is:
    /// one complete set and a network. With no CYW43455 set, the
    /// CYW43456's first absent record is named, as before.
    pub fn missing(&self) -> Option<&'static str> {
        let cyw43456 = if self.firmware.is_empty() {
            Some("no firmware (WIFF)")
        } else if self.nvram.is_empty() {
            Some("no NVRAM (WIFN)")
        } else if self.clm.is_empty() {
            Some("no CLM blob (WIFC)")
        } else {
            None
        };
        if cyw43456.is_some() && !self.cyw43455.complete() {
            cyw43456
        } else if self.network.is_none() {
            Some("no network to join (WIFK)")
        } else {
            None
        }
    }

    /// The set for the chip a bring-up found, or why there is none: an
    /// image packed with only one set runs on the other Pi with Ethernet
    /// alone, and says so once a bring-up.
    pub fn set(&self, kind: Kind) -> Result<Set, &'static str> {
        let s = match kind {
            Kind::Cyw43456 => Set { firmware: self.firmware, nvram: self.nvram, clm: self.clm },
            Kind::Cyw43455 => self.cyw43455,
        };
        if s.complete() {
            Ok(s)
        } else if kind == Kind::Cyw43455 {
            Err("wifi: the image has no CYW43455 (Pi 4) firmware: W55F/W55N/W55C; tools/fetch_wifi_firmware_43455.sh, tools/wifi_stage.sh, then make image")
        } else {
            Err("wifi: the image has no CYW43456 (Pi 400) firmware: WIFF/WIFN/WIFC")
        }
    }
}

/// A WIFK record's network, or None if it is malformed (in which case it
/// is not used: a half-read credential must not be joined with).
pub fn parse_network(b: &'static [u8]) -> Option<Network> {
    let country: [u8; 2] = b.get(..2)?.try_into().ok()?;
    if !country.iter().all(u8::is_ascii_uppercase) {
        return None;
    }
    let n = *b.get(2)? as usize;
    let ssid = b.get(3..3 + n)?;
    let k = *b.get(3 + n)? as usize;
    let passphrase = b.get(4 + n..4 + n + k)?;
    if !(1..=32).contains(&n) || !(k == 0 || (8..=63).contains(&k)) || b.len() != 4 + n + k {
        return None;
    }
    if !passphrase.iter().all(|c| (0x20..=0x7e).contains(c)) {
        return None;
    }
    Some(Network { country, ssid, passphrase })
}

static mut GIVEN: Given = Given::NONE;
static SEALED: AtomicBool = AtomicBool::new(false);

/// One record from the image, by its tag; others are ignored. Core 0
/// only, before the network starts (hv's `extras`).
pub fn record(tag: &[u8; 4], bytes: &'static [u8]) {
    if SEALED.load(Ordering::Acquire) {
        return;
    }
    let g = unsafe { &mut *(&raw mut GIVEN) };
    match tag {
        b"WIFF" => g.firmware = bytes,
        b"WIFN" => g.nvram = bytes,
        b"WIFC" => g.clm = bytes,
        b"W55F" => g.cyw43455.firmware = bytes,
        b"W55N" => g.cyw43455.nvram = bytes,
        b"W55C" => g.cyw43455.clm = bytes,
        b"WIFK" => g.network = parse_network(bytes),
        b"WIFA" if crate::wifi_config::check_ap_key(bytes).is_ok() => g.ap_key = bytes,
        _ => {}
    }
}

/// What core 3 was given. Seals it: records after this are ignored.
pub fn given() -> Given {
    SEALED.store(true, Ordering::Release);
    unsafe { *(&raw const GIVEN) }
}

/// The Wi-Fi interface's IPv4 address (0 until DHCP or the kept note
/// gives one), and whether the station is associated and keyed.
pub static ADDRESS: AtomicU32 = AtomicU32::new(0);
pub static LINKED: AtomicBool = AtomicBool::new(false);

#[cfg(test)]
mod tests {
    use super::*;

    fn leak(v: Vec<u8>) -> &'static [u8] {
        Box::leak(v.into_boxed_slice())
    }

    fn wifk(country: &[u8], ssid: &[u8], pass: &[u8]) -> &'static [u8] {
        let mut v = country.to_vec();
        v.push(ssid.len() as u8);
        v.extend_from_slice(ssid);
        v.push(pass.len() as u8);
        v.extend_from_slice(pass);
        leak(v)
    }

    #[test]
    fn a_well_formed_record_gives_its_network() {
        let n = parse_network(wifk(b"GB", b"testnet", b"hunter2hunter2")).unwrap();
        assert_eq!(n.country, *b"GB");
        assert_eq!(n.ssid, b"testnet");
        assert_eq!(n.passphrase, b"hunter2hunter2");
        let open = parse_network(wifk(b"GB", b"cafe", b"")).unwrap();
        assert!(open.passphrase.is_empty());
    }

    #[test]
    fn malformed_records_give_nothing() {
        assert_eq!(parse_network(wifk(b"gb", b"testnet", b"hunter2hunter2")), None);
        assert_eq!(parse_network(wifk(b"GB", b"", b"hunter2hunter2")), None);
        assert_eq!(parse_network(wifk(b"GB", b"testnet", b"short")), None);
        assert_eq!(parse_network(wifk(b"GB", b"testnet", b"tab\there!!")), None);
        assert_eq!(parse_network(wifk(b"GB", &[b'x'; 33], b"hunter2hunter2")), None);
        let mut long = wifk(b"GB", b"testnet", b"hunter2hunter2").to_vec();
        long.push(0);
        assert_eq!(parse_network(leak(long)), None);
        let short = wifk(b"GB", b"testnet", b"hunter2hunter2");
        assert_eq!(parse_network(&short[..short.len() - 1]), None);
    }

    #[test]
    fn missing_names_the_first_record_absent() {
        let mut g = Given::NONE;
        assert_eq!(g.missing(), Some("no firmware (WIFF)"));
        g.firmware = b"fw";
        g.nvram = b"nv";
        assert_eq!(g.missing(), Some("no CLM blob (WIFC)"));
        g.clm = b"clm";
        assert_eq!(g.missing(), Some("no network to join (WIFK)"));
        g.network = parse_network(wifk(b"GB", b"testnet", b"hunter2hunter2"));
        assert_eq!(g.missing(), None);
    }

    #[test]
    fn either_complete_set_is_enough_and_each_chip_gets_its_own() {
        let mut g = Given::NONE;
        g.network = parse_network(wifk(b"GB", b"testnet", b"hunter2hunter2"));
        g.cyw43455 = Set { firmware: b"fw55", nvram: b"nv55", clm: b"" };
        // An incomplete second set does not hide the first's absence.
        assert_eq!(g.missing(), Some("no firmware (WIFF)"));
        g.cyw43455.clm = b"clm55";
        assert_eq!(g.missing(), None);
        assert_eq!(g.set(Kind::Cyw43455).unwrap().firmware, b"fw55");
        assert!(g.set(Kind::Cyw43456).unwrap_err().contains("CYW43456"));
        g.firmware = b"fw56";
        g.nvram = b"nv56";
        g.clm = b"clm56";
        let s = g.set(Kind::Cyw43456).unwrap();
        assert_eq!((s.firmware, s.nvram, s.clm), (&b"fw56"[..], &b"nv56"[..], &b"clm56"[..]));
        assert_eq!(g.set(Kind::Cyw43455).unwrap().nvram, b"nv55");
        g.cyw43455 = Set::NONE;
        assert!(g.set(Kind::Cyw43455).unwrap_err().contains("CYW43455"));
    }
}
