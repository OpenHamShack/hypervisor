//! Host settings only. No guest EEPROM or image belongs to this format.
//! Explicit encoding (no struct casts), bounded text and CRC protect upgrades.
pub const PATH: &str = "radios/host.settings";
pub const BYTES: usize = 2048;
// Stable base fields through RF stay at their IHVSET01 offsets. Layout 3
// replaces the formerly positional tail with versioned, bounded records.
/// Embedded in linked code and reported by `info`/card listings. The two
/// decimal fields are writer layout and reader layout; never infer from tags.
pub const CAPABILITY: &str = "IHVSETCAP:0003:0003";
/// Inspect only the linked code, never coincidental markers in guest payloads.
pub fn image_capability(image: &[u8]) -> Option<&str> {
    let layout = crate::image::Layout::decode(image).ok()?;
    if layout.len != image.len() { return None; }
    let code = image.get(..layout.code)?;
    let mut found = None;
    for value in code.windows(CAPABILITY.len()) {
        if value.starts_with(b"IHVSETCAP:") && value[14] == b':'
            && value[10..14].iter().chain(&value[15..19]).all(u8::is_ascii_digit) {
            let value = core::str::from_utf8(value).ok()?;
            if found.is_some_and(|old| old != value) { return None; }
            found = Some(value);
        }
    }
    found
}
// 0xff cannot be a legacy USB serial length, so a VID/PID spelling
// XSET cannot be mistaken for this framing marker. Keep this envelope fixed;
// evolve optional records by changing their four-byte versioned tags.
const EXTENSIONS: &[u8; 8] = b"XSET\xff\x01\0\0";
const SPEAKER_BYTES: usize = USB_SPEAKERS * 262;
const CW_BYTES: usize = 9;
pub const TX_DISABLED: &str = "Transmit disabled";
pub type Result<T> = core::result::Result<T, &'static str>;

/// Exact USB UTF-16LE serial payload, or the stable physical topology when
/// iSerialNumber is zero. Never truncate or hash a serial into an identity.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct UsbSpeaker {
    pub vendor: u16,
    pub product: u16,
    pub serial_len: u8,
    pub serial: [u8; 252],
    pub root: u8,
    pub route: u32,
}
impl UsbSpeaker {
    pub const EMPTY: Self = Self {
        vendor: 0, product: 0, serial_len: 0, serial: [0; 252], root: 0, route: 0,
    };
    pub fn new(vendor: u16, product: u16, serial: &[u8], root: u8, route: u32) -> Result<Self> {
        if vendor == 0 || vendor == 0x0c26 || serial.len() > 252 || !serial.len().is_multiple_of(2)
            || root == 0 || route > 0xfffff {
            return Err("invalid USB speaker identity");
        }
        let mut key = Self { vendor, product, ..Self::EMPTY };
        key.serial_len = serial.len() as u8;
        key.serial[..serial.len()].copy_from_slice(serial);
        if serial.is_empty() { key.root = root; key.route = route; }
        Ok(key)
    }
    fn valid(self) -> bool {
        self == Self::EMPTY || (self.vendor != 0 && self.vendor != 0x0c26
            && self.serial_len <= 252 && self.serial_len.is_multiple_of(2)
            && self.serial[self.serial_len as usize..].iter().all(|b| *b == 0)
            && if self.serial_len == 0 { self.root > 0 && self.route <= 0xfffff }
               else { self.root == 0 && self.route == 0 })
    }
}
pub const USB_SPEAKERS: usize = 3;

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Text<const N: usize> {
    bytes: [u8; N],
    len: usize,
}
impl<const N: usize> Text<N> {
    pub const fn empty() -> Self {
        Self {
            bytes: [0; N],
            len: 0,
        }
    }
    pub fn new(s: &str) -> Result<Self> {
        if s.len() > N || !s.bytes().all(|b| (32..=126).contains(&b)) {
            return Err("invalid text or length");
        }
        let mut t = Self::empty();
        t.bytes[..s.len()].copy_from_slice(s.as_bytes());
        t.len = s.len();
        Ok(t)
    }
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
    pub fn clear(&mut self) {
        self.bytes.fill(0);
        self.len = 0;
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ip {
    pub address: [u8; 4],
    pub prefix: u8,
    pub gateway: [u8; 4],
    pub dns: [u8; 4],
}
impl Ip {
    pub fn valid(self) -> bool {
        let a = u32::from_be_bytes(self.address);
        let g = u32::from_be_bytes(self.gateway);
        if !(1..=30).contains(&self.prefix) || !unicast(self.address) {
            return false;
        }
        let mask = u32::MAX << (32 - self.prefix);
        let host = a & !mask;
        host != 0
            && host != !mask
            && (g == 0
                || (unicast(self.gateway)
                    && g & mask == a & mask
                    && g & !mask != 0
                    && g & !mask != !mask
                    && g != a))
            && (self.dns == [0; 4] || unicast(self.dns))
    }
}
fn unicast(a: [u8; 4]) -> bool {
    a[0] != 0 && a[0] != 127 && a[0] < 224 && a != [255; 4]
}
pub fn ipv4(s: &str) -> Result<[u8; 4]> {
    let mut a = [0; 4];
    let mut w = s.split('.');
    for b in &mut a {
        let v = w.next().ok_or("invalid IPv4 address")?;
        if v.is_empty() || !v.bytes().all(|b| b.is_ascii_digit()) {
            return Err("invalid IPv4 address");
        }
        *b = v.parse().map_err(|_| "invalid IPv4 address")?;
    }
    if w.next().is_some() {
        return Err("invalid IPv4 address");
    }
    Ok(a)
}
pub fn static_ip(addr: &str, gw: &str, dns: &str) -> Result<Ip> {
    let (a, p) = addr
        .split_once('/')
        .ok_or("use address/prefix or address/netmask")?;
    let prefix = if p.contains('.') {
        let mask = u32::from_be_bytes(ipv4(p)?);
        let n = mask.leading_ones();
        if mask != u32::MAX.checked_shl(32 - n).unwrap_or(0) {
            return Err("non-contiguous netmask");
        }
        n as u8
    } else {
        p.parse().map_err(|_| "invalid prefix")?
    };
    let ip = Ip {
        address: ipv4(a)?,
        prefix,
        gateway: ipv4(gw)?,
        dns: ipv4(dns)?,
    };
    if !ip.valid() {
        return Err("invalid static address; DHCP selected");
    }
    Ok(ip)
}
/// Indices match the network ABI: built-in, Wi-Fi, USB.
pub fn interface(s: &str) -> Result<usize> {
    match s {
        "builtin" | "eth" => Ok(0),
        "wifi" => Ok(1),
        "usb" => Ok(2),
        _ => Err("interface is builtin|wifi|usb"),
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Rf {
    pub kind: u8,
    pub source: Text<192>,
}
impl Rf {
    pub const fn off() -> Self {
        Self {
            kind: 0,
            source: Text::empty(),
        }
    }
}
/// A USB key is an input source, never a serial/monitor output.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct CwInput {
    pub enabled: bool,
    pub vendor: u16,
    pub product: u16,
    /// HID keyboard usage IDs (default left/right Control).
    pub keys: [u8; 2],
    /// CDC SERIAL_STATE bit positions: DCD=0, DSR=1, RI=3. No CTS bit.
    pub serial: [u8; 2],
}
impl Default for CwInput {
    fn default() -> Self { Self { enabled: false, vendor: 0, product: 0, keys: [0xe0, 0xe4], serial: [0, 1] } }
}
impl CwInput {
    pub fn valid(&self) -> bool {
        self.keys.iter().all(|k| (4..=0xe7).contains(k)) && self.keys[0] != self.keys[1]
            && self.serial.iter().all(|k| [0, 1, 3].contains(k)) && self.serial[0] != self.serial[1]
            && (self.vendor == 0) == (self.product == 0)
    }
}
/// Secrets deliberately implement neither Debug nor Display.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Settings {
    pub ip: [Option<Ip>; 3],
    pub hostname: Text<63>,
    pub split: bool,
    pub audio: [bool; 3],
    pub volume: u8,
    pub brightness: u8,
    pub sleep_s: u32,
    pub deck_light: u8,
    pub deck_turn: u16,
    pub access: u8,
    pub pin: Text<64>,
    pub hosts: [[u8; 4]; 8],
    pub host_count: u8,
    /// 0 picker, 1 last, 2..5 radio index+2.
    pub startup: u8,
    pub last: u8,
    pub ntp: [u8; 4],
    pub utc_offset: i16,
    pub zone: Text<32>,
    pub rf: [Rf; 4],
    pub usb_speakers: [UsbSpeaker; USB_SPEAKERS],
    pub cw_input: CwInput,
    pub update_url: Text<160>,
    pub update_auto: bool,
}
impl Default for Settings {
    fn default() -> Self {
        Self {
            ip: [None; 3],
            hostname: Text::new("icom-hv").unwrap(),
            split: true,
            audio: [true; 3],
            volume: 100,
            brightness: 100,
            sleep_s: 600,
            deck_light: 60,
            deck_turn: 90,
            access: 0,
            pin: Text::empty(),
            hosts: [[0; 4]; 8],
            host_count: 0,
            startup: 0,
            last: 255,
            ntp: [0; 4],
            utc_offset: 0,
            zone: Text::new("UTC").unwrap(),
            rf: [Rf::off(); 4],
            usb_speakers: [UsbSpeaker::EMPTY; USB_SPEAKERS],
            cw_input: CwInput::default(),
            update_url: Text::empty(),
            update_auto: false,
        }
    }
}
impl Settings {
    pub fn validate(&self) -> Result<()> {
        if self.usb_speakers.iter().any(|k| !k.valid()) {
            return Err("invalid saved USB speaker");
        }
        if !self.cw_input.valid() || self.ip.iter().flatten().any(|i| !i.valid())
            || self.volume > 100
            || self.brightness > 100
            || self.deck_light > 100
            || ![0, 90, 180, 270].contains(&self.deck_turn)
            || self.sleep_s > 86400
            || self.access > 2
            || self.host_count > 8
            || self.startup > 5
            || (self.last > 3 && self.last != 255)
            || !(-720..=840).contains(&self.utc_offset)
        {
            return Err("invalid saved settings");
        }
        if !self.update_url.as_str().is_empty() && (!self.update_url.as_str().starts_with("http://") || self.update_url.as_str().bytes().any(|b| b <= 32)) {
            return Err("update URL must be LAN HTTP (stage 1)");
        }
        let h = self.hostname.as_str();
        if h.is_empty()
            || h.starts_with('-')
            || h.ends_with('-')
            || !h.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-')
        {
            return Err("invalid hostname");
        }
        if self.access == 1 && self.pin.as_str().len() < 4 {
            return Err("PIN/passphrase needs 4 to 64 characters");
        }
        if self.access == 2
            && (self.host_count == 0
                || self.hosts[..self.host_count as usize]
                    .iter()
                    .any(|a| !unicast(*a)))
        {
            return Err("allowed hosts needs 1 to 8 unicast IPv4 addresses");
        }
        if self.ntp != [0; 4] && !unicast(self.ntp) {
            return Err("invalid NTP server");
        }
        for r in self.rf {
            if r.kind > 2 || (r.kind != 0 && r.source.as_str().is_empty()) {
                return Err("invalid RF source");
            }
        }
        Ok(())
    }
    pub fn encode(&self) -> Result<[u8; BYTES]> {
        self.validate()?;
        let mut b = [0u8; BYTES];
        b[..8].copy_from_slice(b"IHVSET01");
        let mut w = Codec { b: &mut b, at: 8 };
        for ip in self.ip {
            w.put(&[ip.is_some() as u8]);
            let i = ip.unwrap_or_default();
            w.put(&i.address);
            w.put(&[i.prefix]);
            w.put(&i.gateway);
            w.put(&i.dns);
        }
        w.text(self.hostname);
        w.put(&[self.split as u8]);
        for a in self.audio {
            w.put(&[a as u8]);
        }
        w.put(&[self.volume, self.brightness, self.deck_light]);
        w.put(&self.sleep_s.to_le_bytes());
        w.put(&self.deck_turn.to_le_bytes());
        w.put(&[self.access, self.host_count, self.startup, self.last]);
        w.text(self.pin);
        for a in self.hosts {
            w.put(&a);
        }
        w.put(&self.ntp);
        w.put(&self.utc_offset.to_le_bytes());
        w.text(self.zone);
        for rf in self.rf {
            w.put(&[rf.kind]);
            w.text(rf.source);
        }
        w.put(EXTENSIONS);
        w.section(b"USB1", SPEAKER_BYTES);
        for key in self.usb_speakers {
            w.put(&key.vendor.to_le_bytes());
            w.put(&key.product.to_le_bytes());
            w.put(&[key.serial_len]);
            w.put(&key.serial);
            w.put(&[key.root]);
            w.put(&key.route.to_le_bytes());
        }
        w.section(b"CWK1", CW_BYTES);
        w.put(&[self.cw_input.enabled as u8]);
        w.put(&self.cw_input.vendor.to_le_bytes());
        w.put(&self.cw_input.product.to_le_bytes());
        w.put(&self.cw_input.keys);
        w.put(&self.cw_input.serial);
        w.section(b"UPD1",162);
        w.text(self.update_url);
        w.put(&[self.update_auto as u8]);
        let crc = hv_core::crc32::update(0, &b[..BYTES - 4]);
        b[BYTES - 4..].copy_from_slice(&crc.to_le_bytes());
        Ok(b)
    }
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != BYTES
            || &bytes[..8] != b"IHVSET01"
            || hv_core::crc32::update(0, &bytes[..BYTES - 4]).to_le_bytes() != bytes[BYTES - 4..]
        {
            return Err("damaged or unknown host settings");
        }
        let mut b = [0; BYTES];
        b.copy_from_slice(bytes);
        let mut r = Codec { b: &mut b, at: 8 };
        let mut s = Self::default();
        for i in &mut s.ip {
            let present = r.boolean()?;
            let ip = Ip {
                address: r.take(),
                prefix: r.take::<1>()[0],
                gateway: r.take(),
                dns: r.take(),
            };
            *i = present.then_some(ip);
        }
        s.hostname = r.read_text()?;
        s.split = r.boolean()?;
        for a in &mut s.audio {
            *a = r.boolean()?;
        }
        s.volume = r.take::<1>()[0];
        s.brightness = r.take::<1>()[0];
        s.deck_light = r.take::<1>()[0];
        s.sleep_s = u32::from_le_bytes(r.take());
        s.deck_turn = u16::from_le_bytes(r.take());
        s.access = r.take::<1>()[0];
        s.host_count = r.take::<1>()[0];
        s.startup = r.take::<1>()[0];
        s.last = r.take::<1>()[0];
        s.pin = r.read_text()?;
        for a in &mut s.hosts {
            *a = r.take();
        }
        s.ntp = r.take();
        s.utc_offset = i16::from_le_bytes(r.take());
        s.zone = r.read_text()?;
        for rf in &mut s.rf {
            rf.kind = r.take::<1>()[0];
            rf.source = r.read_text()?;
        }
        if &r.b[r.at..r.at + EXTENSIONS.len()] == EXTENSIONS {
            r.at += EXTENSIONS.len();
            let mut seen = [false; 3];
            while r.at < BYTES - 4 {
                if r.b[r.at..BYTES - 4].iter().all(|b| *b == 0) { break; }
                // Check before reading: hostile lengths must never reach the
                // fixed-field codec or include the file CRC in their payload.
                if BYTES - 4 - r.at < 6 { return Err("short settings section"); }
                let tag = r.take::<4>();
                let len = u16::from_le_bytes(r.take()) as usize;
                let end = r.at.checked_add(len).filter(|n| *n <= BYTES - 4)
                    .ok_or("invalid settings section length")?;
                match &tag {
                    b"USB1" => {
                        if seen[0] || len != SPEAKER_BYTES { return Err("invalid USB1 section"); }
                        seen[0] = true;
                        s.read_speakers(&mut r);
                    }
                    b"CWK1" => {
                        if seen[1] || len != CW_BYTES { return Err("invalid CWK1 section"); }
                        seen[1] = true;
                        s.read_cw(&mut r)?;
                    }
                    b"UPD1" => {
                        if seen[2] || len != 162 { return Err("invalid UPD1 section"); }
                        seen[2] = true;
                        s.update_url = r.read_text()?;
                        s.update_auto = r.boolean()?;
                    }
                    // The tag includes its version. Future tags/versions are
                    // optional, and cannot move access, PIN or host fields.
                    _ => {}
                }
                r.at = end;
            }
        } else {
            // Integration 9: zero tail. Integration 10: fixed USB slots,
            // optional CWK1; an earlier key-only build placed CWK1 after RF.
            // A VID/PID spelling CWK1 is still a valid speaker identity.
            let key_only = &r.b[r.at..r.at + 4] == b"CWK1"
                && r.b[r.at + 4] <= 1
                && r.b[r.at + 13..r.at + SPEAKER_BYTES].iter().all(|b| *b == 0);
            if !key_only { s.read_speakers(&mut r); }
            if &r.b[r.at..r.at + 4] == b"CWK1" {
                r.at += 4;
                s.read_cw(&mut r)?;
            }
            // Legacy tails had no framing. Their CRC is checked above; do
            // not reject opaque trailing data from a later legacy writer.
        }
        s.validate()?;
        b.fill(0);
        Ok(s)
    }
    fn read_speakers(&mut self, r: &mut Codec<'_>) {
        for key in &mut self.usb_speakers {
            key.vendor = u16::from_le_bytes(r.take());
            key.product = u16::from_le_bytes(r.take());
            key.serial_len = r.take::<1>()[0];
            key.serial = r.take();
            key.root = r.take::<1>()[0];
            key.route = u32::from_le_bytes(r.take());
        }
    }
    fn read_cw(&mut self, r: &mut Codec<'_>) -> Result<()> {
        self.cw_input.enabled = r.boolean()?;
        self.cw_input.vendor = u16::from_le_bytes(r.take());
        self.cw_input.product = u16::from_le_bytes(r.take());
        self.cw_input.keys = r.take();
        self.cw_input.serial = r.take();
        Ok(())
    }
    pub fn startup_radio(&self) -> Option<usize> {
        match self.startup {
            1 => (self.last < 4).then_some(self.last as usize),
            2..=5 => Some(self.startup as usize - 2),
            _ => None,
        }
    }
}
struct Codec<'a> {
    b: &'a mut [u8; BYTES],
    at: usize,
}
impl Codec<'_> {
    fn section(&mut self, tag: &[u8; 4], len: usize) {
        self.put(tag);
        self.put(&(len as u16).to_le_bytes());
    }
    fn put(&mut self, v: &[u8]) {
        self.b[self.at..self.at + v.len()].copy_from_slice(v);
        self.at += v.len();
    }
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let a = self.b[self.at..self.at + N].try_into().unwrap();
        self.at += N;
        a
    }
    fn text<const N: usize>(&mut self, t: Text<N>) {
        self.put(&[t.len as u8]);
        self.put(&t.bytes);
    }
    fn read_text<const N: usize>(&mut self) -> Result<Text<N>> {
        let n = self.take::<1>()[0] as usize;
        let b = self.take::<N>();
        if n > N || b[n..].iter().any(|v| *v != 0) {
            return Err("invalid saved text");
        }
        Text::new(core::str::from_utf8(&b[..n]).map_err(|_| "invalid saved text")?)
    }
    fn boolean(&mut self) -> Result<bool> {
        match self.take::<1>()[0] {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err("invalid saved boolean"),
        }
    }
}
/// Filenames are never accepted from a reset request: this is the entire set.
pub const RESET_FILES: [&str; 7] = [
    PATH,
    "radios/wifi.lst",
    "radios/rsba1.login",
    "radios/ic7300.net",
    "radios/ic9700.net",
    "radios/ic705.net",
    "radios/ic7610.net",
];
pub fn private(path: &str) -> bool {
    path.split(['/', '\\']).any(|p| {
        let p = p.trim_end_matches([' ', '.']);
        p.eq_ignore_ascii_case("host.settings")
            || p.get(..14)
                .is_some_and(|v| v.eq_ignore_ascii_case("host.settings."))
            || p.eq_ignore_ascii_case("rsba1.login")
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn checksum(b: &mut [u8; BYTES]) {
        let crc = hv_core::crc32::update(0, &b[..BYTES - 4]);
        b[BYTES - 4..].copy_from_slice(&crc.to_le_bytes());
    }
    fn base_end(_: &[u8; BYTES]) -> usize {
        // Fixed IHVSET01 field widths, independent of extension markers.
        8 + 3 * 14 + 64 + 1 + 3 + 3 + 4 + 2 + 4 + 65 + 8 * 4 + 4 + 2 + 33 + 4 * 194
    }
    fn legacy_file(s: &Settings) -> [u8; BYTES] {
        let mut b = s.encode().unwrap();
        let tail = base_end(&b);
        let mut raw = std::vec::Vec::new();
        for k in s.usb_speakers {
            raw.extend(k.vendor.to_le_bytes()); raw.extend(k.product.to_le_bytes());
            raw.push(k.serial_len); raw.extend(k.serial); raw.push(k.root); raw.extend(k.route.to_le_bytes());
        }
        raw.extend(b"CWK1"); raw.push(s.cw_input.enabled as u8);
        raw.extend(s.cw_input.vendor.to_le_bytes()); raw.extend(s.cw_input.product.to_le_bytes());
        raw.extend(s.cw_input.keys); raw.extend(s.cw_input.serial);
        b[tail..BYTES - 4].fill(0);
        b[tail..tail + raw.len()].copy_from_slice(&raw);
        checksum(&mut b); b
    }
    #[test]
    fn future_file_keeps_open_token_and_host_policies_readable() {
        for access in 0..=2 {
            let mut s = Settings::default();
            s.access = access;
            s.pin = Text::new("synthetic-future-pin").unwrap();
            s.host_count = 1; s.hosts[0] = [10, 44, 0, 2];
            s.usb_speakers[0] = UsbSpeaker::new(0x08bb, 0x2902, b"A\0", 1, 0).unwrap();
            s.cw_input.enabled = true;
            let mut future = s.encode().unwrap();
            let start = base_end(&future) + EXTENSIONS.len();
            // Unknown version before known sections, containing marker-like
            // bytes, plus an unknown trailing section. The reader skips both.
            let known_end = start + 6 + SPEAKER_BYTES + 6 + CW_BYTES;
            future.copy_within(start..known_end, start + 10);
            future[start..start + 10].copy_from_slice(b"USB2\x04\0CWK1");
            future[known_end + 10..known_end + 20].copy_from_slice(b"FUT9\x04\0\xff\x01\x02\x03");
            checksum(&mut future);
            assert!(Settings::decode(&future).unwrap() == s);
            assert!(Settings::decode(&legacy_file(&s)).unwrap() == s);
            let mut int9 = s.encode().unwrap();
            let tail = base_end(&int9);
            int9[tail..BYTES - 4].fill(0); checksum(&mut int9);
            let old = Settings::decode(&int9).unwrap();
            assert_eq!(old.access, access); assert!(old.pin == s.pin); assert_eq!(old.hosts, s.hosts);
        }
    }
    #[test]
    fn framed_sections_are_bounded_and_known_versions_are_validated() {
        let b = Settings::default().encode().unwrap();
        let at = base_end(&b) + EXTENSIONS.len();
        for len in [0u16, 785, 787, u16::MAX] {
            let mut bad = b; bad[at + 4..at + 6].copy_from_slice(&len.to_le_bytes()); checksum(&mut bad);
            assert!(Settings::decode(&bad).is_err());
        }
        let mut bad = b;
        let cw = at + 6 + SPEAKER_BYTES;
        bad[cw + 6] = 2; checksum(&mut bad);
        assert!(Settings::decode(&bad).is_err());
        // A future version defaults only that optional feature.
        let mut newer = b; newer[cw + 3] = b'2'; checksum(&mut newer);
        assert!(Settings::decode(&newer).unwrap().cw_input == CwInput::default());
        let mut short = b;
        let end = cw + 6 + CW_BYTES;
        short[end..end + 6].copy_from_slice(b"FUT1\xff\xff"); checksum(&mut short);
        assert!(Settings::decode(&short).is_err());
    }
    #[test]
    fn speaker_keys_round_trip_exact_serial_or_physical_port() {
        let mut s = Settings::default();
        let serial = UsbSpeaker::new(0x08bb, 0x2902, b"A\0", 1, 0x32).unwrap();
        assert!(serial == UsbSpeaker::new(0x08bb, 0x2902, b"A\0", 2, 0x54).unwrap());
        assert!(serial != UsbSpeaker::new(0x08bb, 0x2902, b"B\0", 1, 0x32).unwrap());
        s.usb_speakers[0] = serial;
        s.usb_speakers[1] = UsbSpeaker::new(0x08bb, 0x2902, &[], 1, 0x32).unwrap();
        assert!(s.usb_speakers[1] != UsbSpeaker::new(0x08bb, 0x2902, &[], 1, 0x42).unwrap());
        s.usb_speakers[2] = UsbSpeaker::new(0x08bb, 0x2902, &[0xff; 252], 1, 0).unwrap();
        assert!(Settings::decode(&s.encode().unwrap()).unwrap() == s);
        assert!(UsbSpeaker::new(0x0c26, 1, &[], 1, 0).is_err());
        assert!(UsbSpeaker::new(1, 1, &[0; 254], 1, 0).is_err());
        assert!(Settings::decode(&Settings::default().encode().unwrap()).unwrap().usb_speakers == [UsbSpeaker::EMPTY; USB_SPEAKERS]);
    }
    #[test]
    fn combined_extensions_preserve_speakers_and_legacy_key_records() {
        let mut s = Settings::default();
        s.usb_speakers[1] = UsbSpeaker::new(0x08bb, 0x2902, b"A\0", 1, 0).unwrap();
        // A speaker VID/PID may spell the extension marker. It is still
        // a speaker record, not a legacy key-only record.
        s.usb_speakers[0] = UsbSpeaker::new(0x5743, 0x314b, &[], 1, 0).unwrap();
        s.usb_speakers[2] = UsbSpeaker::new(0x5358, 0x5445, &[], 1, 0).unwrap();
        assert!(Settings::decode(&legacy_file(&s)).unwrap() == s);
        s.cw_input.enabled = true;
        s.cw_input.vendor = 0x1234;
        s.cw_input.product = 0x5678;
        assert!(Settings::decode(&s.encode().unwrap()).unwrap() == s);
        let mut legacy = legacy_file(&s);
        let tail = base_end(&legacy);
        let cw = tail + SPEAKER_BYTES;
        legacy.copy_within(cw..cw + 13, tail);
        legacy[tail + 13..BYTES - 4].fill(0);
        checksum(&mut legacy);
        let restored = Settings::decode(&legacy).unwrap();
        assert!(restored.cw_input == s.cw_input);
        assert!(restored.usb_speakers == [UsbSpeaker::EMPTY; USB_SPEAKERS]);
    }
    #[test]
    fn round_trip_and_corruption() {
        let mut s = Settings::default();
        s.pin = Text::new("invented PIN 1234").unwrap();
        s.access = 1;
        s.ip[2] = Some(static_ip("10.44.0.2/24", "10.44.0.1", "10.44.0.1").unwrap());
        s.rf[1] = Rf {
            kind: 2,
            source: Text::new("recordings/example.wav").unwrap(),
        };
        let b = s.encode().unwrap();
        assert!(Settings::decode(&b).unwrap() == s);
        for i in 0..BYTES {
            let mut bad = b;
            bad[i] ^= 1;
            assert!(Settings::decode(&bad).is_err());
        }
        assert!(Settings::decode(&b[..100]).is_err());
    }
    #[test]
    fn static_addresses_and_masks() {
        assert_eq!(
            static_ip("10.44.0.2/255.255.255.0", "10.44.0.1", "0.0.0.0")
                .unwrap()
                .prefix,
            24
        );
        for a in [
            "10.44.0.0/24",
            "10.44.0.255/24",
            "224.0.0.2/24",
            "10.44.0.2/33",
            "10.44.0.2/255.0.255.0",
        ] {
            assert!(static_ip(a, "0.0.0.0", "0.0.0.0").is_err());
        }
        assert!(static_ip("10.44.0.2/24", "10.45.0.1", "0.0.0.0").is_err());
    }
    #[test]
    fn boot_choice_and_reset_allowlist() {
        let mut s = Settings::default();
        assert_eq!(s.startup_radio(), None);
        s.startup = 1;
        s.last = 2;
        assert_eq!(s.startup_radio(), Some(2));
        s.startup = 2;
        assert_eq!(s.startup_radio(), Some(0));
        assert!(
            RESET_FILES
                .iter()
                .all(|p| !p.ends_with(".eep") && !p.ends_with(".img") && !p.contains("flash"))
        );
        assert!(private("RADIOS/HOST.SETTINGS. "));
    }
}

/// Display-only offset. NTP and every radio clock remain UTC.
pub fn display_seconds(utc: i64, offset: i16) -> i64 {
    utc + offset as i64 * 60
}
#[cfg(test)]
mod clock_tests {
    #[test]
    fn offsets_only_change_display_time() {
        assert_eq!(super::display_seconds(1700000000, 60), 1700003600);
        assert_eq!(super::display_seconds(1700000000, -300), 1699982000);
    }
}

#[cfg(test)]
mod cw_settings_tests {
    use super::*;
    #[test]
    fn older_zero_extensions_default_to_disabled_key_input() {
        let mut bytes=Settings::default().encode().unwrap();
        // Locate our tagged extension; remove it to model the preceding
        // format, without changing any pre-existing setting fields.
        let at=bytes.windows(4).position(|b|b==b"CWK1").unwrap();
        bytes[at..BYTES-4].fill(0);
        let crc=hv_core::crc32::update(0,&bytes[..BYTES-4]);
        bytes[BYTES-4..].copy_from_slice(&crc.to_le_bytes());
        assert!(Settings::decode(&bytes).unwrap().cw_input==CwInput::default());
    }
}

#[cfg(test)]
mod update_settings_tests {
    use super::*;
    #[test]
    fn update_settings_fit_roundtrip_and_legacy_defaults_require_a_tap() {
        let mut s=Settings::default();assert!(!s.update_auto);assert!(s.update_url.as_str().is_empty());
        s.update_url=Text::new("http://10.0.0.1:8080/updates/manifest.bin").unwrap();s.update_auto=true;
        let mut b=s.encode().unwrap();assert!(Settings::decode(&b).unwrap()==s);
        // Strip only the new optional section, keeping all established offsets.
        let at=b.windows(4).position(|w|w==b"UPD1").unwrap();b[at..BYTES-4].fill(0);
        let crc=hv_core::crc32::update(0,&b[..BYTES-4]);b[BYTES-4..].copy_from_slice(&crc.to_le_bytes());
        let old=Settings::decode(&b).unwrap();assert!(!old.update_auto);assert!(old.update_url.as_str().is_empty());
    }
}
