//! Cooperative Ethernet downloader. Persistent state has no heap allocations:
//! the install arena must return to empty between card operations.
use super::{
    http::{Response, Url},
    *,
};
use crate::update_identity as identity;
use cardstore::settings::{Settings, Text};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use smoltcp::{
    iface::{Interface, SocketHandle, SocketSet},
    socket::tcp,
    wire::Ipv4Address,
};

pub const IDLE: u32 = 0;
pub const CHECKING: u32 = 1;
pub const AVAILABLE: u32 = 2;
pub const DOWNLOADING: u32 = 3;
pub const INSTALLING: u32 = 4;
pub const RESTARTING: u32 = 5;
pub const ERROR: u32 = 6;
pub const CURRENT: u32 = 7;
pub static JOB: AtomicU32 = AtomicU32::new(0); // 1 check, 2 install; set by local touch UI only
pub static BUSY: AtomicBool = AtomicBool::new(false);
pub static BANK_OK: AtomicBool = AtomicBool::new(identity::RELEASE == 0);
#[derive(Clone, Copy)]
pub struct Status {
    pub phase: u32,
    pub percent: u32,
    pub release: u64,
    pub target: usize,
    pub message: Text<160>,
}
static STATUS: crate::settings::Shared<Status> = crate::settings::Shared::new(Status {
    phase: IDLE,
    percent: 0,
    release: 0,
    target: 0,
    message: Text::empty(),
});
pub fn status() -> Status {
    STATUS.with(|s| *s)
}
fn show(phase: u32, percent: u32, release: u64, target: usize, message: &str) {
    STATUS.with(|s| {
        *s = Status {
            phase,
            percent,
            release,
            target,
            message: Text::new(message).unwrap_or_else(|_| Text::empty()),
        }
    });
    BUSY.store(
        matches!(phase, CHECKING | DOWNLOADING | INSTALLING | RESTARTING),
        Ordering::Release,
    );
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Idle,
    Manifest,
    Offer,
    Prepare(usize),
    Request(usize),
    Image(usize),
    Commit(usize),
    Restart,
}
pub struct Client {
    socket: SocketHandle,
    key: [u8; 32],
    state: State,
    url: Option<Url>,
    configured: Text<160>,
    signed: [u8; MANIFEST_MAX],
    signed_len: usize,
    response: Option<Response>,
    request: [u8; 384],
    request_len: usize,
    sent: usize,
    began: u64,
    last: u64,
    next_check: u64,
    port: u16,
}
impl Client {
    pub fn new(socket: SocketHandle, key: [u8; 32]) -> Self {
        Self {
            socket,
            key,
            state: State::Idle,
            url: None,
            configured: Text::empty(),
            signed: [0; MANIFEST_MAX],
            signed_len: 0,
            response: None,
            request: [0; 384],
            request_len: 0,
            sent: 0,
            began: 0,
            last: 0,
            next_check: 0,
            port: 49152,
        }
    }
    pub fn busy(&self) -> bool {
        matches!(
            self.state,
            State::Manifest | State::Prepare(_) | State::Request(_) | State::Image(_) | State::Commit(_) | State::Restart
        )
    }
    fn start(
        &mut self,
        sockets: &mut SocketSet,
        iface: &mut Interface,
        url: Url,
        limit: usize,
        expected: Option<usize>,
        now: u64,
    ) -> Result<()> {
        let s = sockets.get_mut::<tcp::Socket>(self.socket);
        s.abort();
        self.port = if self.port == 65535 {
            49152
        } else {
            self.port + 1
        };
        s.connect(
            iface.context(),
            (Ipv4Address::from(url.ip), url.port),
            self.port,
        )
        .map_err(|_| "cannot connect to update host")?;
        let request = format!(
            "GET /{} HTTP/1.0\r\nHost: {}\r\nConnection: close\r\nAccept-Encoding: identity\r\n\r\n",
            url.path.as_str(),
            url.authority.as_str()
        );
        if request.len() > self.request.len() {
            return Err("update request too large");
        }
        self.request[..request.len()].copy_from_slice(request.as_bytes());
        self.request_len = request.len();
        self.sent = 0;
        self.response = Some(Response::new(limit, expected));
        self.began = now;
        self.last = now;
        Ok(())
    }
    fn fail(&mut self, sockets: &mut SocketSet, error: &str) {
        sockets.get_mut::<tcp::Socket>(self.socket).abort();
        self.response = None;
        self.state = State::Idle;
        show(ERROR, 0, 0, 0, error);
    }
    fn manifest(&self) -> Result<Manifest> {
        Manifest::verify(&self.signed[..self.signed_len], &self.key)
    }
    /// Socket work and card work are separate so synchronous FAT operations
    /// can lend the network to card_io without aliasing sockets or the interface.
    pub fn network_step(
        &mut self, sockets: &mut SocketSet, iface: &mut Interface,
        out: &mut [u8], cfg: &Settings, allowed: bool, now: u64,
    ) -> bool {
        match self.advance_network(sockets, iface, out, cfg, allowed, now) {
            Ok(restart) => restart,
            Err(e) => { self.fail(sockets, e); false }
        }
    }
    pub fn card_work(&mut self, mut dev: impl BlockDevice, out: &[u8], auto: bool) {
        if let Err(e) = self.advance_card(&mut dev, out, auto) {
            self.state = State::Idle;
            show(ERROR, 0, 0, 0, e);
        }
    }
    fn advance_card(&mut self, mut dev: impl BlockDevice, out: &[u8], auto: bool) -> Result<()> {
        if self.state == State::Offer && auto {
            let m = self.manifest()?;
            if !attempted(&mut dev, m.release) { self.state = State::Prepare(1); }
        }
        match self.state {
            State::Prepare(from) => {
                let m = self.manifest()?;
                // Radios first, picker last. Reuse validates actual image bytes.
                let index = if from >= m.entries.len() { 0 } else { from };
                let e = &m.entries[index];
                show(INSTALLING, 0, m.release, e.id, "Checking card for unchanged image");
                self.state = if e.id != 0 && reuse(&mut dev, &m, e, identity::RELEASE, &self.key)? {
                    State::Prepare(index + 1)
                } else { State::Request(index) };
            }
            State::Commit(index) => {
                let m = self.manifest()?;
                let e = &m.entries[index];
                let bytes = out.get(..e.len).ok_or("update staging bounds")?;
                if e.id == 0 {
                    install(dev, &self.signed[..self.signed_len], &self.key, identity::RELEASE, bytes)?;
                    self.state = State::Restart;
                    show(RESTARTING, 100, m.release, 0, "Restarting picker on trial");
                } else {
                    stage_radio(&mut dev, &m, e, bytes, &self.key)?;
                    self.state = State::Prepare(index + 1);
                }
            }
            _ => {}
        }
        Ok(())
    }
    #[cfg(test)]
    pub fn step(
        &mut self, dev: impl BlockDevice, sockets: &mut SocketSet,
        iface: &mut Interface, out: &mut [u8], cfg: &Settings, allowed: bool, now: u64,
    ) -> bool {
        match self.advance(dev, sockets, iface, out, cfg, allowed, now) {
            Ok(restart) => restart,
            Err(e) => { self.fail(sockets, e); false }
        }
    }
    #[cfg(test)]
    fn advance(
        &mut self, dev: impl BlockDevice, sockets: &mut SocketSet,
        iface: &mut Interface, out: &mut [u8], cfg: &Settings, allowed: bool, now: u64,
    ) -> Result<bool> {
        let restart = self.advance_network(sockets, iface, out, cfg, allowed, now)?;
        self.advance_card(dev, out, cfg.update_auto && allowed)?;
        if matches!(self.state, State::Request(_)) {
            self.advance_network(sockets, iface, out, cfg, allowed, now)?;
        }
        Ok(restart || self.state == State::Restart)
    }
    // identity::RELEASE is generated at build time and is 0 in a
    // development build, which makes `<=` look absurd to clippy there.
    #[allow(clippy::absurd_extreme_comparisons)]
    fn advance_network(
        &mut self,
        sockets: &mut SocketSet,
        iface: &mut Interface,
        out: &mut [u8],
        cfg: &Settings,
        allowed: bool,
        now: u64,
    ) -> Result<bool> {
        if self.state == State::Restart {
            return Ok(true);
        }
        if cfg.update_url != self.configured {
            self.configured = cfg.update_url;
            self.next_check = 0;
            self.state = State::Idle;
            self.response = None;
            self.signed_len = 0;
            sockets.get_mut::<tcp::Socket>(self.socket).abort();
            show(IDLE, 0, 0, 0, "Update source changed");
        }
        let job = JOB.swap(0, Ordering::AcqRel);
        if !allowed {
            if self.busy() {
                return Err("update deferred while picker is busy or on trial");
            }
            return Ok(false);
        }
        if self.configured.as_str().is_empty() {
            show(IDLE, 0, 0, 0, "Set a LAN update URL to check releases");
            return Ok(false);
        }
        if !self.busy() && (job == 1 || (self.state == State::Idle && now >= self.next_check)) {
            self.next_check = now + 3_600_000_000;
            self.url = Some(Url::parse(self.configured.as_str())?);
            show(CHECKING, 0, 0, 0, "Checking signed manifest");
            self.state = State::Manifest;
            return self
                .start(sockets, iface, self.url.unwrap(), MANIFEST_MAX, None, now)
                .map(|_| false);
        }
        if self.state == State::Offer {
            if job == 2 { self.state = State::Prepare(1); }
            return Ok(false);
        }
        if let State::Request(index) = self.state {
            let m = self.manifest()?;
            let e = &m.entries[index];
            show(DOWNLOADING, 0, m.release, e.id, "Downloading and verifying image");
            let name = format!("{}.img", hex(&e.hash));
            self.start(sockets, iface, self.url.ok_or("update URL missing")?.sibling(&name)?, e.len, Some(e.len), now)?;
            self.state = State::Image(index);
            return Ok(false);
        }
        if matches!(self.state, State::Prepare(_) | State::Commit(_)) { return Ok(false); }
        if !self.busy() {
            return Ok(false);
        }
        if now.saturating_sub(self.last) > 30_000_000
            || now.saturating_sub(self.began) > 600_000_000
        {
            return Err("update download timed out");
        }
        let s = sockets.get_mut::<tcp::Socket>(self.socket);
        if s.can_send() && self.sent < self.request_len {
            let n = s
                .send_slice(&self.request[self.sent..self.request_len])
                .map_err(|_| "HTTP send failed")?;
            self.sent += n;
            if n != 0 {
                self.last = now;
            }
        }
        // Bound per-pass work so the network/touch/health loop keeps ticking.
        let response = self.response.as_mut().ok_or("missing HTTP response")?;
        for _ in 0..8 {
            if !s.can_recv() {
                break;
            }
            let mut b = [0; 4096];
            let n = s.recv_slice(&mut b).map_err(|_| "HTTP read failed")?;
            if n == 0 {
                break;
            }
            self.last = now;
            response.feed(&b[..n], out)?;
        }
        if let Some(total) = response.length {
            STATUS.with(|s| s.percent = (response.received as u64 * 100 / total as u64) as u32);
        }
        if !response.complete() {
            if !s.is_open() || (self.sent != 0 && !s.may_recv() && !s.can_recv()) {
                response.finish()?;
            }
            return Ok(false);
        }
        let len = response.finish()?;
        s.abort();
        self.response = None;
        match self.state {
            State::Manifest => {
                self.signed[..len].copy_from_slice(&out[..len]);
                self.signed_len = len;
                let m = self.manifest()?;
                if m.release <= identity::RELEASE {
                    self.state = State::Idle;
                    show(CURRENT, 100, m.release, 0, "This picker is up to date");
                } else {
                    self.state = State::Offer;
                    show(
                        AVAILABLE,
                        0,
                        m.release,
                        0,
                        &format!(
                            "Release {} ({}). Tap Install update.",
                            m.release, m.entries[0].version
                        ),
                    );
                }
            }
            State::Image(index) => {
                let m = self.manifest()?;
                let e = &m.entries[index];
                verify_image(&m, e, &out[..len])?;
                show(
                    INSTALLING,
                    100,
                    m.release,
                    e.id,
                    "Writing verified image to card",
                );
                self.state = State::Commit(index);
            }
            _ => return Err("invalid updater state"),
        }
        Ok(false)
    }
}
pub fn hex(bytes: &[u8]) -> String {
    use core::fmt::Write;
    let mut s = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        let _ = write!(s, "{b:02x}");
    }
    s
}

#[cfg(test)]
pub(crate) static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::{Signer, SigningKey};
    use smoltcp::{
        iface::{Config, SocketStorage},
        phy::{self, DeviceCapabilities, Medium},
        time::Instant,
        wire::{EthernetAddress, HardwareAddress, IpCidr},
    };
    struct Nic;
    struct Token;
    impl phy::RxToken for Token {
        fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
            f(&[])
        }
    }
    impl phy::TxToken for Token {
        fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, n: usize, f: F) -> R {
            f(&mut vec![0; n])
        }
    }
    impl phy::Device for Nic {
        type RxToken<'a> = Token;
        type TxToken<'a> = Token;
        fn receive(&mut self, _: Instant) -> Option<(Token, Token)> {
            None
        }
        fn transmit(&mut self, _: Instant) -> Option<Token> {
            Some(Token)
        }
        fn capabilities(&self) -> DeviceCapabilities {
            let mut c = DeviceCapabilities::default();
            c.medium = Medium::Ethernet;
            c.max_transmission_unit = 1514;
            c
        }
    }
    struct Disk {
        bytes: Vec<u8>,
        writes: usize,
    }
    impl BlockDevice for Disk {
        fn sectors(&self) -> u64 {
            self.bytes.len() as u64 / 512
        }
        fn read(&mut self, s: u64, b: &mut [u8]) -> fatfs::Result<()> {
            let at = s as usize * 512;
            b.copy_from_slice(self.bytes.get(at..at + b.len()).ok_or(fatfs::Error::Io)?);
            Ok(())
        }
        fn write(&mut self, s: u64, b: &[u8]) -> fatfs::Result<()> {
            let at = s as usize * 512;
            self.bytes
                .get_mut(at..at + b.len())
                .ok_or(fatfs::Error::Io)?
                .copy_from_slice(b);
            self.writes += 1;
            Ok(())
        }
    }
    #[test]
    fn an_offer_needs_a_tap_or_explicit_auto_setting_and_failed_auto_is_not_retried() {
        let _guard = TEST_LOCK.lock().unwrap();
        let key = SigningKey::from_bytes(&[0x42; 32]);
        let mut signed = Vec::from(*b"IHVUPD01");
        signed.extend_from_slice(&2u64.to_le_bytes());
        signed.extend_from_slice(&7u64.to_le_bytes());
        signed.extend_from_slice(&[2, 0, 0, 0, 0, 0, 0, 0]);
        for id in 0..2 {
            signed.extend_from_slice(&[id, 0, 0, 0, 0, 0, 0, 0]);
            signed.extend_from_slice(&7u64.to_le_bytes());
            signed.extend_from_slice(b"v1\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0");
            signed.extend_from_slice(&8192u64.to_le_bytes());
            signed.extend_from_slice(&[0; 32]);
        }
        let sig = key.sign(&signed);
        signed.extend_from_slice(&sig.to_bytes());
        let mut storage = [SocketStorage::EMPTY];
        let mut sockets = SocketSet::new(&mut storage[..]);
        let mut rx = [0; 8192];
        let mut tx = [0; 2048];
        let handle = sockets.add(tcp::Socket::new(
            tcp::SocketBuffer::new(&mut rx[..]),
            tcp::SocketBuffer::new(&mut tx[..]),
        ));
        let mut iface = Interface::new(
            Config::new(HardwareAddress::Ethernet(EthernetAddress([
                2, 0, 0, 0, 0, 2,
            ]))),
            &mut Nic,
            Instant::from_millis(0),
        );
        iface.update_ip_addrs(|ips| {
            ips.push(IpCidr::new(Ipv4Address::new(10, 0, 0, 2).into(), 24))
                .unwrap();
        });
        let mut disk = Disk {
            bytes: vec![0; 8 << 20],
            writes: 0,
        };
        let mut opts = fatfs::format::Options::for_size(disk.sectors());
        opts.fat16 = true;
        opts.spc = 1;
        fatfs::format::format(&mut disk, &opts).unwrap();
        let mut client = Client::new(handle, key.verifying_key().to_bytes());
        let mut cfg = Settings::default();
        cfg.update_url = Text::new("http://10.0.0.1/manifest.bin").unwrap();
        client.configured = cfg.update_url;
        client.url = Some(Url::parse(cfg.update_url.as_str()).unwrap());
        client.signed[..signed.len()].copy_from_slice(&signed);
        client.signed_len = signed.len();
        client.state = State::Offer;
        let mut out = vec![0; 8192];
        JOB.store(0, Ordering::Release);
        let writes = disk.writes;
        client
            .advance(&mut disk, &mut sockets, &mut iface, &mut out, &cfg, true, 1)
            .unwrap();
        assert!(client.state == State::Offer);
        assert_eq!(disk.writes, writes);
        JOB.store(2, Ordering::Release);
        client
            .advance(
                &mut disk,
                &mut sockets,
                &mut iface,
                &mut out,
                &cfg,
                false,
                2,
            )
            .unwrap();
        assert!(client.state == State::Offer);
        cfg.update_auto = true;
        client
            .advance(&mut disk, &mut sockets, &mut iface, &mut out, &cfg, true, 3)
            .unwrap();
        assert!(matches!(client.state, State::Image(1)));
        assert_eq!(disk.writes, writes);
        sockets.get_mut::<tcp::Socket>(handle).abort();
        client.state = State::Offer;
        client.response = None;
        {
            let mut v = super::super::mount(&mut disk).unwrap();
            v.mkdir("updates").unwrap();
            v.write_verified("updates/attempt.bin", &2u64.to_le_bytes())
                .unwrap();
        }
        client
            .advance(&mut disk, &mut sockets, &mut iface, &mut out, &cfg, true, 4)
            .unwrap();
        assert!(client.state == State::Offer);
        JOB.store(2, Ordering::Release);
        client
            .advance(&mut disk, &mut sockets, &mut iface, &mut out, &cfg, true, 5)
            .unwrap();
        assert!(matches!(client.state, State::Image(1)));
        client
            .advance(
                &mut disk,
                &mut sockets,
                &mut iface,
                &mut out,
                &cfg,
                true,
                31_000_006,
            )
            .unwrap_err();
        client.fail(&mut sockets, "timeout");
        assert!(!BUSY.load(Ordering::Acquire));
    }
}
