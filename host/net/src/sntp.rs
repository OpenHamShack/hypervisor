//! The time of day from the network (SNTP, RFC 4330), for the radio's
//! clock. Core 3 asks; core 0 sets the radio's RTC from the answer
//! (hv's netclock.rs), through `WALL_OFFSET_US`.
//!
//! **Why.** The Pi has no clock of its own, so until this hv seeded the
//! radio's RTC from the time stamped into the image when it was packed
//! (pack_image.py's TIME record): every boot of a card image started at its
//! build time, and the Pi 4's LCD showed that.
//!
//! **Which server.** The DHCP lease's router first (a home router often
//! answers NTP, and asking it needs nothing beyond the lease), then a fixed
//! address set at build time (`ICOM_HV_NTP`, dotted quad; default
//! 162.159.200.1, Cloudflare's anycast time.cloudflare.com, chosen because
//! its address is documented as stable). A router that has not answered
//! twice is not asked again until a later answer fails. No DNS: smoltcp
//! would need its DNS socket and a name server, for a fallback that one
//! fixed address covers; and no DHCP option 42, which smoltcp's client
//! does not hand out.
//!
//! **What is published.** Not a time but the offset of Unix time from the
//! host's counter (`micros()`, CNTPCT in microseconds, the same on every
//! core): Unix microseconds = counter microseconds + `WALL_OFFSET_US`. Core
//! 0 can then read the time whenever it likes from its own counter, and a
//! single 64-bit word is the whole hand-over. `WALL_SETS` counts answers,
//! so core 0 looks again only when there is a new one.
//!
//! **Accuracy.** One exchange, the server's transmit time corrected by half
//! the round trip less its own holding time: a few milliseconds on a LAN,
//! tens across the internet, far inside the radio's whole-second clock.
//! Asked again every 15 minutes, which is what catches the RTC's drift: it
//! counts on the guest's clock, which stolen time slows.

use core::sync::atomic::{AtomicU32, AtomicU64}; #[cfg(not(feature="usb-gps"))] use core::sync::atomic::Ordering;

pub const PORT: u16 = 123;
/// Our side's UDP port: fixed, so a reply is easy to match; above the
/// registered range.
pub const LOCAL_PORT: u16 = 50123;
/// Seconds from the NTP era's start (1900) to the Unix epoch.
const NTP_UNIX: u64 = 2_208_988_800;

/// Unix microseconds less `micros()`, once there has been an answer (0
/// until then).
pub static WALL_OFFSET_US: AtomicU64 = AtomicU64::new(0);
/// Answers published.
pub static WALL_SETS: AtomicU32 = AtomicU32::new(0);

/// The build's fallback server (`ICOM_HV_NTP`), or the default.
pub fn fallback() -> [u8; 4] {
    option_env!("ICOM_HV_NTP").and_then(parse_ipv4).unwrap_or([162, 159, 200, 1])
}

pub fn parse_ipv4(s: &str) -> Option<[u8; 4]> {
    let mut out = [0u8; 4];
    let mut it = s.trim().split('.');
    for o in &mut out {
        *o = it.next()?.parse().ok()?;
    }
    it.next().is_none().then_some(out)
}

/// A client request whose transmit time is `cookie`: the server echoes it
/// as the originate time, which is how its answer is matched. Our own
/// time is not known, so the cookie is the counter, not a clock.
pub fn request(cookie: u64) -> [u8; 48] {
    let mut p = [0u8; 48];
    p[0] = 0x23; // LI 0, version 4, mode 3 (client)
    p[40..48].copy_from_slice(&cookie.to_be_bytes());
    p
}

/// An NTP timestamp as Unix microseconds.
fn unix_us(ts: &[u8]) -> i64 {
    let secs = u32::from_be_bytes(ts[..4].try_into().unwrap()) as i64;
    let frac = u32::from_be_bytes(ts[4..8].try_into().unwrap()) as i64;
    // Era 0 ends in 2036; a seconds count below 1970's is taken as era 1.
    let secs = if secs < NTP_UNIX as i64 { secs + (1 << 32) } else { secs };
    (secs - NTP_UNIX as i64) * 1_000_000 + ((frac * 1_000_000) >> 32)
}

/// The Unix time, in microseconds, at the moment the answer arrived:
/// `sent` and `got` are our counter's microseconds at the request and the
/// answer, `cookie` what the request carried.
pub fn parse(reply: &[u8], cookie: u64, sent: u64, got: u64) -> Result<i64, &'static str> {
    if reply.len() < 48 {
        return Err("short answer");
    }
    let (li, vn, mode) = (reply[0] >> 6, reply[0] >> 3 & 7, reply[0] & 7);
    if mode != 4 || !(3..=4).contains(&vn) {
        return Err("not a server's answer");
    }
    // A kiss-o'-death (stratum 0) or an unsynchronised server.
    if li == 3 || !(1..=15).contains(&reply[1]) {
        return Err("server not synchronised");
    }
    if reply[24..32] != cookie.to_be_bytes() {
        return Err("not an answer to our request");
    }
    if reply[40..48] == [0; 8] {
        return Err("no transmit time");
    }
    let (t2, t3) = (unix_us(&reply[32..40]), unix_us(&reply[40..48]));
    // The round trip less the server's own holding time; half of it is the
    // way back.
    let held = (t3 - t2).max(0);
    let trip = (got.saturating_sub(sent) as i64 - held).max(0);
    Ok(t3 + trip / 2)
}

/// What the loop should do next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ask {
    /// Send `request(cookie)` to this server now.
    Send { server: [u8; 4], cookie: u64 },
    Wait,
}

/// When to ask whom.
pub struct Client {
    fallback: [u8; 4],
    /// The request in flight: server, cookie, sent at.
    pending: Option<([u8; 4], u64, u64)>,
    next_at: u64,
    /// Unanswered requests to the router in a row.
    router_misses: u32,
    pub answers: u32,
    pub last_server: [u8; 4],
}

const TIMEOUT_US: u64 = 2_000_000;
/// Until the first answer: a lost packet costs a few seconds, not minutes.
const RETRY_US: u64 = 5_000_000;
const AGAIN_US: u64 = 15 * 60 * 1_000_000;
/// After the first answer, a failure is tried again in a minute.
const RETRY_SYNCED_US: u64 = 60_000_000;

impl Client {
    pub fn new(fallback: [u8; 4]) -> Client {
        Client { fallback, pending: None, next_at: 0, router_misses: 0, answers: 0, last_server: [0; 4] }
    }

    /// The loop's call, with the interface's router (None: no lease yet, or
    /// no address, and nothing is sent).
    pub fn poll(&mut self, now: u64, router: Option<[u8; 4]>, have_address: bool) -> Ask {
        if let Some((server, _, sent)) = self.pending {
            if now < sent + TIMEOUT_US {
                return Ask::Wait;
            }
            self.pending = None;
            if Some(server) == router {
                self.router_misses += 1;
                // Straight on to the fallback: the router simply may not
                // run NTP.
                self.next_at = now;
            } else {
                self.next_at = now + if self.answers == 0 { RETRY_US } else { RETRY_SYNCED_US };
                // Give the router another chance after the fallback fails.
                self.router_misses = 0;
            }
        }
        if !have_address || now < self.next_at {
            return Ask::Wait;
        }
        let server = match router {
            Some(r) if r != [0; 4] && self.router_misses < 2 => r,
            _ => self.fallback,
        };
        let cookie = now | 1 << 63;
        self.pending = Some((server, cookie, now));
        Ask::Send { server, cookie }
    }

    /// A datagram from `from` on our port: the Unix microseconds at `now`,
    /// if it answers the request in flight.
    pub fn answer(&mut self, now: u64, from: [u8; 4], bytes: &[u8]) -> Option<Result<i64, &'static str>> {
        let (server, cookie, sent) = self.pending?;
        if from != server {
            return None;
        }
        let r = parse(bytes, cookie, sent, now);
        if r.is_ok() {
            self.pending = None;
            self.answers += 1;
            self.last_server = server;
            self.next_at = now + AGAIN_US;
        }
        Some(r)
    }
}

/// A Unix time as a UTC calendar date and time, for the log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Civil {
    pub year: i64,
    pub month: u32,
    pub day: u32,
    pub secs: u32,
}

impl Civil {
    pub fn of(unix: i64) -> Civil {
        // Howard Hinnant's days-to-civil.
        let z = unix.div_euclid(86_400) + 719_468;
        let era = z.div_euclid(146_097);
        let doe = z - era * 146_097;
        let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
        let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        let mp = (5 * doy + 2) / 153;
        let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
        let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
        let year = yoe + era * 400 + (month <= 2) as i64;
        Civil { year, month, day, secs: unix.rem_euclid(86_400) as u32 }
    }
}

impl core::fmt::Display for Civil {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = self.secs;
        write!(f, "{:04}-{:02}-{:02} {:02}:{:02}:{:02}", self.year, self.month, self.day, s / 3600, s / 60 % 60, s % 60)
    }
}

/// Publish an answer for core 0: `unix_us` at counter microseconds `now`.
pub fn publish(now: u64, unix_us: i64) { #[cfg(feature="usb-gps")] { crate::gps::network_time(now,unix_us); return; }
    #[cfg(not(feature="usb-gps"))] WALL_OFFSET_US.store((unix_us as u64).wrapping_sub(now), Ordering::Relaxed);
    #[cfg(not(feature="usb-gps"))] WALL_SETS.fetch_add(1, Ordering::Release);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ntp(unix_us: i64) -> [u8; 8] {
        let s = (unix_us / 1_000_000) as u64 + NTP_UNIX;
        let f = ((unix_us % 1_000_000) as u64) * (1 << 32) / 1_000_000 + 1;
        ((s as u32 as u64) << 32 | f).to_be_bytes()
    }

    fn reply(cookie: u64, rx: i64, tx: i64) -> [u8; 48] {
        let mut p = [0u8; 48];
        p[0] = 0x24; // version 4, server
        p[1] = 2;
        p[24..32].copy_from_slice(&cookie.to_be_bytes());
        p[32..40].copy_from_slice(&ntp(rx));
        p[40..48].copy_from_slice(&ntp(tx));
        p
    }

    // 2026-11-23 22:00:00 UTC.
    const T: i64 = 1_795_471_200_000_000;

    #[test]
    fn the_time_is_the_servers_plus_half_the_way() {
        // Sent at counter 1 s, answered 40 ms later; the server held it 2 ms.
        let p = reply(7, T, T + 2_000);
        assert_eq!(parse(&p, 7, 1_000_000, 1_040_000), Ok(T + 2_000 + 19_000));
        assert_eq!(parse(&p, 8, 1_000_000, 1_040_000), Err("not an answer to our request"));
        let mut bad = p;
        bad[1] = 0;
        assert_eq!(parse(&bad, 7, 0, 0), Err("server not synchronised"));
        bad = p;
        bad[0] = 0x23;
        assert_eq!(parse(&bad, 7, 0, 0), Err("not a server's answer"));
        assert_eq!(parse(&p[..40], 7, 0, 0), Err("short answer"));
    }

    #[test]
    fn the_request_is_a_v4_client_carrying_the_cookie() {
        let r = request(0x0123_4567_89ab_cdef);
        assert_eq!(r[0], 0x23);
        assert_eq!(&r[40..], &0x0123_4567_89ab_cdefu64.to_be_bytes());
        assert!(r[1..40].iter().all(|&b| b == 0));
    }

    #[test]
    fn router_first_then_the_fallback_then_every_fifteen_minutes() {
        let fb = [162, 159, 200, 1];
        let router = Some([192, 168, 1, 1]);
        let mut c = Client::new(fb);
        assert_eq!(c.poll(0, router, false), Ask::Wait, "nothing without an address");
        let Ask::Send { server, .. } = c.poll(10, router, true) else { panic!() };
        assert_eq!(server, [192, 168, 1, 1]);
        assert_eq!(c.poll(1_000_000, router, true), Ask::Wait, "waiting for the answer");
        // The router is silent twice; the fallback is asked straight after each.
        let Ask::Send { server, .. } = c.poll(2_000_010, router, true) else { panic!() };
        assert_eq!(server, [192, 168, 1, 1]);
        let Ask::Send { server, cookie } = c.poll(4_000_010, router, true) else { panic!() };
        assert_eq!(server, fb);
        // A stray datagram from elsewhere is not an answer.
        assert_eq!(c.answer(4_010_010, [10, 0, 0, 1], &reply(cookie, T, T)), None);
        assert_eq!(c.answer(4_010_010, fb, &reply(cookie, T, T)), Some(Ok(T + 5_000)));
        assert_eq!(c.answers, 1);
        assert_eq!(c.poll(4_010_010 + 60_000_000, router, true), Ask::Wait);
        let Ask::Send { server, .. } = c.poll(4_010_010 + AGAIN_US, router, true) else { panic!() };
        assert_eq!(server, fb, "the router, twice silent, is not asked again");
    }

    #[test]
    fn a_failed_fallback_is_retried_soon_before_the_first_answer() {
        let fb = [1, 2, 3, 4];
        let mut c = Client::new(fb);
        assert!(matches!(c.poll(0, None, true), Ask::Send { server: [1, 2, 3, 4], .. }));
        assert_eq!(c.poll(TIMEOUT_US, None, true), Ask::Wait);
        assert!(matches!(c.poll(TIMEOUT_US + RETRY_US, None, true), Ask::Send { .. }));
    }

    #[test]
    fn civil_dates() {
        extern crate std;
        use std::string::ToString;
        assert_eq!(Civil::of(T / 1_000_000).to_string(), "2026-11-23 22:00:00");
        assert_eq!(Civil::of(0).to_string(), "1970-01-01 00:00:00");
        assert_eq!(Civil::of(951_782_400 + 86_399).to_string(), "2000-02-29 23:59:59");
    }

    #[test]
    fn the_fallback_address_parses() {
        assert_eq!(parse_ipv4("162.159.200.1"), Some([162, 159, 200, 1]));
        assert_eq!(parse_ipv4("1.2.3"), None);
        assert_eq!(parse_ipv4("1.2.3.4.5"), None);
        assert_eq!(parse_ipv4("1.2.3.256"), None);
        assert_eq!(fallback(), parse_ipv4(option_env!("ICOM_HV_NTP").unwrap_or("162.159.200.1")).unwrap());
    }
}
