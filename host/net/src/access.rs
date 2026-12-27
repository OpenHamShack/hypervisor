//! Per-connection authentication. Requests and PINs never implement Debug.
use cardstore::settings::Settings;
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use smoltcp::socket::tcp;
static FAILURES: AtomicU32 = AtomicU32::new(0);
static RETRY_AT: AtomicU64 = AtomicU64::new(0);
fn policy() -> (Settings, u32) {
    #[cfg(any(test, feature = "pi400"))]
    { crate::settings::access_policy() }
    #[cfg(not(any(test, feature = "pi400")))]
    { (Settings::default(), 0) }
}
fn same(a: &[u8], b: &[u8]) -> bool {
    let mut d = a.len() ^ b.len();
    for i in 0..64 {
        d |= (a.get(i).copied().unwrap_or(0) ^ b.get(i).copied().unwrap_or(0)) as usize;
    }
    d == 0
}
pub struct Session {
    authenticated: bool,
    revision: u32,
    pub reset_until: Option<u64>,
}
impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}
impl Session {
    pub const fn new() -> Self {
        Self {
            authenticated: false,
            revision: 0,
            reset_until: None,
        }
    }
    pub fn reset(&mut self) {
        *self = Self::new();
    }
    pub fn allowed_with(&mut self, p: &Settings, peer: [u8; 4], revision: u32) -> bool {
        if self.revision != revision {
            self.authenticated = false;
            self.revision = revision;
            self.reset_until = None;
        }
        match p.access {
            0 => true,
            1 => self.authenticated,
            2 => p.hosts[..p.host_count as usize].contains(&peer),
            _ => false,
        }
    }
    pub fn allowed(&mut self, peer: [u8; 4]) -> bool {
        let (policy, revision) = policy();
        self.allowed_with(&policy, peer, revision)
    }
    pub fn authenticate_with(&mut self, p: &Settings, pin: &[u8], revision: u32) -> bool {
        let ok = p.access != 1 || same(pin, p.pin.as_str().as_bytes());
        self.authenticated = ok;
        self.revision = revision;
        ok
    }
    pub fn auth(&mut self, pin: &[u8], now_ms: u64) -> Result<(), &'static str> {
        if now_ms < RETRY_AT.load(Ordering::Relaxed) {
            return Err("authentication rate limited");
        }
        let (policy, revision) = policy();
        if self.authenticate_with(&policy, pin, revision) {
            return Ok(());
        }
        let n = FAILURES.fetch_add(1, Ordering::Relaxed).min(6);
        RETRY_AT.store(now_ms + ((1u64 << n).min(60)) * 1000, Ordering::Relaxed);
        Err("authentication failed")
    }
    /// Run before parsing or executing *any* control command, including reads.
    /// `true` means the authentication preamble was consumed.
    pub fn control(
        &mut self,
        line: &[u8],
        peer: [u8; 4],
        now_ms: u64,
    ) -> Result<bool, &'static str> {
        let line = line.strip_suffix(b"\r").unwrap_or(line);
        if let Some(token) = line.strip_prefix(b"auth ") {
            if !(1..=64).contains(&token.len()) || !token.iter().all(|b| (32..=126).contains(b)) {
                return Err("invalid authentication request");
            }
            self.auth(token, now_ms)?;
            // Authentication alone must not override an allowed-host policy.
            if !self.allowed(peer) {
                return Err("authentication required");
            }
            return Ok(true);
        }
        if self.allowed(peer) {
            Ok(false)
        } else {
            Err("authentication required")
        }
    }
    pub fn reset_confirm(&mut self, confirm: bool, now: u64) -> bool {
        if confirm {
            self.reset_until.take().is_some_and(|end| now <= end)
        } else {
            self.reset_until = Some(now + 4000);
            false
        }
    }
}
pub fn peer(s: &tcp::Socket<'_>) -> [u8; 4] {
    s.remote_endpoint()
        .map(|e| match e.addr {
            smoltcp::wire::IpAddress::Ipv4(a) => a.octets(),
        })
        .unwrap_or([0; 4])
}
/// Gate binary and line services before any input reaches a radio/pointer.
/// Open connections retain the previous wire protocol. Protected clients send
/// `auth PASSPHRASE\n` once on *each* connection, then the normal bytes.
pub struct Guard {
    used: bool,
    session: Session,
    line: [u8; 80],
    len: usize,
    overflow: bool,
    active: bool,
}
impl Default for Guard {
    fn default() -> Self {
        Self::new()
    }
}
impl Guard {
    pub const fn new() -> Self {
        Self {
            used: false,
            session: Session::new(),
            line: [0; 80],
            len: 0,
            overflow: false,
            active: false,
        }
    }
    pub fn used(&self) -> bool {
        self.used
    }
    pub fn step(&mut self, s: &mut tcp::Socket<'_>, now_ms: u64) -> bool {
        if !matches!(s.state(), tcp::State::Established | tcp::State::CloseWait) {
            self.session.reset();
            self.line.fill(0);
            self.len = 0;
            self.overflow = false;
            self.active = false;
            return false;
        }
        if !self.active {
            self.session.reset();
            self.active = true;
        }
        if self.session.allowed(peer(s)) {
            self.used = true;
            return true;
        }
        if self.used {
            s.abort();
            self.used = false;
            return false;
        }
        while s.can_recv() {
            let mut b = [0];
            if s.recv_slice(&mut b).unwrap_or(0) == 0 {
                break;
            }
            if b[0] == b'\n' {
                let n = self.len;
                self.len = 0;
                let ok = if !self.overflow {
                    self.line[..n].strip_prefix(b"auth ").is_some_and(|p| {
                        self.session
                            .auth(p.strip_suffix(b"\r").unwrap_or(p), now_ms)
                            .is_ok()
                    })
                } else {
                    false
                };
                self.line.fill(0);
                self.overflow = false;
                let _ = s.send_slice(if ok {
                    b"ok authenticated\n"
                } else {
                    b"err authentication required\n"
                });
                let allowed = ok && self.session.allowed(peer(s));
                if allowed {
                    self.used = true;
                }
                return allowed;
            } else if self.len < self.line.len() {
                self.line[self.len] = b[0];
                self.len += 1;
            } else {
                self.overflow = true;
            }
        }
        false
    }
}
#[cfg(all(target_arch = "aarch64", target_os = "none"))]
pub fn now_ms() -> u64 {
    #[cfg(feature = "pi400")]
    {
        bcm2711::micros() / 1000
    }
    #[cfg(not(feature = "pi400"))]
    {
        bcm2710_usb::time::micros() / 1000
    }
}
#[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
pub fn now_ms() -> u64 {
    0
}
#[cfg(test)]
mod tests {
    use super::*;
    use cardstore::settings::Text;
    #[test]
    fn connection_scope_revocation_and_host_policy() {
        let mut p = Settings::default();
        let mut a = Session::new();
        let mut b = Session::new();
        assert!(a.allowed_with(&p, [10, 0, 0, 1], 0));
        p.access = 1;
        p.pin = Text::new("invented-passphrase").unwrap();
        assert!(!a.allowed_with(&p, [10, 0, 0, 1], 1));
        assert!(!a.authenticate_with(&p, b"wrong", 1));
        assert!(a.authenticate_with(&p, b"invented-passphrase", 1));
        assert!(a.allowed_with(&p, [10, 0, 0, 1], 1));
        assert!(!b.allowed_with(&p, [10, 0, 0, 1], 1));
        assert!(!a.allowed_with(&p, [10, 0, 0, 1], 2));
        p.access = 2;
        p.host_count = 1;
        p.hosts[0] = [10, 0, 0, 1];
        assert!(b.allowed_with(&p, [10, 0, 0, 1], 3));
        assert!(!b.allowed_with(&p, [10, 0, 0, 2], 3));
        a.reset();
        assert!(!a.reset_confirm(true, 1));
        assert!(!a.reset_confirm(false, 100));
        assert!(!a.reset_confirm(true, 4101));
        assert!(!a.reset_confirm(false, 5000));
        assert!(a.reset_confirm(true, 5001));
    }
    #[test]
    fn comparison_is_exact() {
        assert!(same(b"example 1234", b"example 1234"));
        assert!(!same(b"example 1234", b"example 123"));
        assert!(!same(b"example 1234", b"example 1235"));
    }
}

/// Native radio UDP/TCP has no text-auth preamble. PIN mode keeps it closed;
/// use the host CI-V port, or an allowed-host policy for native clients.
pub fn native_allowed(peer: [u8; 4]) -> bool {
    let (p, _) = policy();
    p.access == 0 || (p.access == 2 && p.hosts[..p.host_count as usize].contains(&peer))
}

pub fn rf_allowed() -> bool {
    #[cfg(any(test, feature = "pi400"))]
    {
        crate::settings::RF_ENABLED.load(Ordering::Relaxed)
    }
    #[cfg(not(any(test, feature = "pi400")))]
    {
        true
    }
}
