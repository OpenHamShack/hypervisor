//! GENET-only live experiments. The control socket lends a command to the
//! core-3 owner; this module touches only the supplied GENET driver.
use core::fmt::{self, Write};
use genet::{Counts, Delay, Link};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Status,
    Delay(Delay),
    Speed(u16),
    Test(u16),
    Ping(u16),
}
pub fn parse<'a>(w: &mut impl Iterator<Item = &'a str>) -> Result<Command, &'static str> {
    Ok(match w.next() {
        Some("status") => Command::Status,
        Some("delay") => Command::Delay(match w.next() {
            Some("mac-id") => Delay::MacIdMode,
            Some("no-id") => Delay::NoIdMode,
            _ => return Err("genet delay mac-id|no-id"),
        }),
        Some("speed") => Command::Speed(match w.next() {
            Some("auto") => 0,
            Some("1000") => 1000,
            Some("100") => 100,
            _ => return Err("genet speed auto|1000|100"),
        }),
        Some("ping")=>Command::Ping(w.next().and_then(|n|n.parse().ok()).filter(|n|*n<=64).ok_or("genet ping 0..64")?),
        Some("test") => Command::Test(
            w.next()
                .and_then(|s| s.parse::<u16>().ok())
                .filter(|&n| n <= 4096)
                .ok_or("genet test 0..4096")?,
        ),
        _ => return Err("genet status|delay|speed|test"),
    })
}
pub struct Reply {
    pub bytes: [u8; 2048],
    pub len: usize,
}
impl Reply {
    fn new() -> Self {
        Self {
            bytes: [0; 2048],
            len: 0,
        }
    }
}
impl Write for Reply {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        if self.len + s.len() > self.bytes.len() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}
pub trait Driver {
    fn status(&mut self) -> Result<genet::diagnostics::Status, genet::Error>;
    fn delay(&mut self, mode: Delay);
    fn speed(&mut self, mbps: u16) -> Result<(), genet::Error>;
    fn counts(&self) -> Counts;
    fn mac(&self) -> [u8; 6];
    fn send(&mut self, frame: &[u8]) -> Result<(), genet::Error>;
}
impl<B: genet::Bus, D: genet::Dma, C: genet::Clock> Driver for genet::Genet<'_, B, D, C> {
    fn status(&mut self) -> Result<genet::diagnostics::Status, genet::Error> {
        self.diagnostic_status()
    }
    fn delay(&mut self, mode: Delay) {
        self.diagnostic_delay(mode);
    }
    fn speed(&mut self, mbps: u16) -> Result<(), genet::Error> {
        self.advertise_speed(mbps)
    }
    fn counts(&self) -> Counts {
        self.counts()
    }
    fn mac(&self) -> [u8; 6] {
        self.mac()
    }
    fn send(&mut self, frame: &[u8]) -> Result<(), genet::Error> {
        self.send(frame)
    }
}
struct Test {
    deadline: u64,
    next: u64,
    requested: u16,
    sent: u16,
    replies: u32,
    before: Counts,
    ip: [u8; 4],
    router: [u8; 4],
}
pub struct Session {
    before: Counts,
    test: Option<Test>,
    ping:Option<crate::ping::Ping>,
}
impl Session {
    pub fn new() -> Self {
        Self {
            before: Counts::default(),
            test: None,
            ping:None,
        }
    }
    /// Observe only GENET receive frames; ARP replies must name our test
    /// address and gateway. A switch need not echo broadcast requests.
    pub fn cancel(&mut self) {
        self.ping=None;
        self.test = None;
    }
    pub fn observe(&mut self, frame: &[u8]) {
        if let Some(p)=self.ping.as_mut(){p.observe(frame);}
        if let Some(t) = self.test.as_mut() {
            if frame.len() >= 42
                && frame[12..22] == [8, 6, 0, 1, 8, 0, 6, 4, 0, 2]
                && frame[28..32] == t.router
                && frame[38..42] == t.ip
            {
                t.replies = t.replies.wrapping_add(1);
            }
        }
    }
    /// None means a paced test is still running. Every call does at most
    /// one queued TX; other interfaces and sockets keep being polled.
    pub fn execute(
        &mut self,
        driver: Option<&mut impl Driver>,
        command: Command,
        address: Option<crate::usb_ether::Address>,
        now: u64,
    ) -> Option<Reply> {
        let mut out = Reply::new();
        let Some(d) = driver else {
            let _ = writeln!(out, "err GENET is off");
            self.test = None;self.ping=None;
            return Some(out);
        };
        match command {
            Command::Status => match d.status() {
                Ok(s) => {
                    let (mbps, full) = match s.link {
                        Link::Down => (0, false),
                        Link::Up { mbps, full } => (mbps, full),
                    };
                    let c = d.counts();
                    let _ = write!(
                        out,
                        "ok link={} speed={mbps} duplex={} delay={} anar={:04x} anlpar={:04x} gbcr={:04x} gbsr={:04x} rx={} tx={} rx_errors={} tx_full={} tx_no_link={} seen={} sent={} rx_prod={} rx_cons={} tx_prod={} tx_cons={} rx_dma={:08x} tx_dma={:08x} umac={:08x} mib_c00_d7c=",
                        if mbps == 0 { "down" } else { "up" },
                        if full { "full" } else { "half" },
                        delay_name(s.delay),
                        s.phy[0],
                        s.phy[1],
                        s.phy[2],
                        s.phy[3],
                        c.rx_frames,
                        c.tx_frames,
                        c.rx_errors,
                        c.tx_full,
                        c.tx_no_link,
                        c.rx_frames.wrapping_sub(self.before.rx_frames),
                        c.tx_frames.wrapping_sub(self.before.tx_frames),
                        s.rings[0],
                        s.rings[1],
                        s.rings[2],
                        s.rings[3],
                        s.rx_dma,
                        s.tx_dma,
                        s.umac
                    );
                    for (i, v) in s.mib.iter().enumerate() {
                        let _ = write!(out, "{}{:08x}", if i == 0 { "" } else { "," }, v);
                    }
                    let _ = writeln!(out);
                }
                Err(e) => {
                    let _ = writeln!(out, "err {}", e.describe());
                }
            },
            Command::Delay(mode) => {
                d.delay(mode);
                self.before = d.counts();
                let _ = writeln!(out, "ok delay={}", delay_name(mode));
            }
            Command::Speed(mbps) => match d.speed(mbps) {
                Ok(()) => {
                    self.before = d.counts();
                    let _ = writeln!(
                        out,
                        "ok speed={} autoneg=restarted",
                        if mbps == 0 {
                            "auto"
                        } else if mbps == 100 {
                            "100"
                        } else {
                            "1000"
                        }
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "err {}", e.describe());
                }
            },
            Command::Ping(n)=>{
                if self.ping.is_none(){let Some((ip,_,router))=address else{let _=writeln!(out,"err GENET needs an address and gateway");return Some(out);};self.ping=crate::ping::Ping::new(ip,router,d.mac(),n,now);}
                let Some(p)=self.ping.as_mut()else{let _=writeln!(out,"err GENET ping needs an address, gateway and count 0..64");return Some(out);};
                if p.done(now){let _=writeln!(out,"ok ping_requested={} ping_sent={} ping_replies={}",p.requested,p.sent,p.replies);self.ping=None;}
                else {if let Some(frame)=p.frame(now){match d.send(&frame){Ok(())=>p.accepted(now),Err(genet::Error::Full)=>{},Err(e)=>{let _=writeln!(out,"err {}",e.describe());self.ping=None;return Some(out);}}}return None;}
            },
            Command::Test(n) => {
                if self.test.is_none() {
                    let Some((ip, _, router)) = address.filter(|a| a.0 != [0; 4] && a.2 != [0; 4])
                    else {
                        let _ = writeln!(out, "err GENET needs an address and gateway");
                        return Some(out);
                    };
                    self.test = Some(Test {
                        deadline: now + n as u64 * 1000 + 2_000_000,
                        next: now,
                        requested: n,
                        sent: 0,
                        replies: 0,
                        before: d.counts(),
                        ip,
                        router,
                    });
                }
                let t = self.test.as_mut().unwrap();
                if now >= t.deadline {
                    let c = d.counts();
                    let _ = writeln!(
                        out,
                        "ok requested={} sent={} replies={} seen={} rx_errors={}",
                        t.requested,
                        t.sent,
                        t.replies,
                        c.rx_frames.wrapping_sub(t.before.rx_frames),
                        c.rx_errors.wrapping_sub(t.before.rx_errors)
                    );
                    self.test = None;
                } else {
                    if now >= t.next && t.sent < t.requested {
                        let mut frame = [0u8; 60];
                        let mac = d.mac();
                        frame[..6].fill(0xff);
                        frame[6..12].copy_from_slice(&mac);
                        frame[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 1]);
                        frame[22..28].copy_from_slice(&mac);
                        frame[28..32].copy_from_slice(&t.ip);
                        frame[38..42].copy_from_slice(&t.router);
                        match d.send(&frame) {
                            Ok(()) => t.sent += 1,
                            Err(genet::Error::Full) => {}
                            Err(e) => {
                                let _ = writeln!(out, "err {} sent={}", e.describe(), t.sent);
                                self.test = None;
                                return Some(out);
                            }
                        }
                        t.next = now + 1000;
                    }
                    return None;
                }
            }
        }
        Some(out)
    }
}
pub fn delay_name(delay: Delay) -> &'static str {
    match delay {
        Delay::MacIdMode => "mac-id",
        Delay::NoIdMode => "no-id",
    }
}
