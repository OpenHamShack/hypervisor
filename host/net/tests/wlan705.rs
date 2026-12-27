//! SPI -> NWP -> production rings/Ports -> mock Udp/Tcp socket boundary.
//! No OS sockets, NIC, Pi, firmware file or wall-clock polling required.
use bcm2710_net::{guest_udp::{self as u, Udp, SendError, IFACES}, guest_tcp::{Tcp, SLOTS}};
use hv_core::{guestnet as g, udpframe::{self, Header}};
use ic705::wlan::{self, Nwp, Lan};
use std::collections::VecDeque;

struct Radio { n: Nwp, now: u64 }
impl Radio {
    fn new() -> Self {
        let mut r = Self { n: Nwp::new(), now: 0 };
        r.n.set_lan(Some(Lan { ip: [192,168,1,144], mask: [255,255,255,0], gateway: [192,168,1,1], dns: [192,168,1,1] }));
        r.n.pins(0, false, true);
        r.n.pins(1, true, true);
        assert_eq!(r.message().0, wlan::OP_INIT_COMPLETE);
        r
    }
    fn command(&mut self, op: u16, body: &[u8]) {
        let len = (body.len() + 3) & !3;
        let mut f = wlan::H2N_SYNC.to_le_bytes().to_vec();
        f.extend(op.to_le_bytes()); f.extend((len as u16).to_le_bytes());
        f.extend(body); f.resize(8 + len, 0);
        for b in f { self.n.byte(self.now, b); }
    }
    fn message(&mut self) -> (u16, Vec<u8>) {
        for _ in 0..8 {
            if self.n.irq() { break; }
            self.now = self.n.next_event_ns().expect("pending message must have a deadline").max(self.now);
            self.n.step(self.now);
        }
        assert!(self.n.irq());
        for b in wlan::CNYS.to_le_bytes() { self.n.byte(self.now, b); }
        let h: Vec<u8> = (0..16).map(|_| self.n.byte(self.now, 255)).collect();
        assert_eq!(&h[..4], &wlan::N2H_SYNC.to_le_bytes());
        let len = u16::from_le_bytes([h[6],h[7]]) as usize - 8;
        let a = (0..len).map(|_| self.n.byte(self.now, 255)).collect();
        (u16::from_le_bytes([h[4],h[5]]), a)
    }
    fn reply(&mut self, op: u16, status: i16) -> Vec<u8> {
        let (got, a) = self.message(); assert_eq!(got, op);
        assert_eq!(i16::from_le_bytes([a[0],a[1]]), status);
        a
    }
    fn socket(&mut self, tcp: bool) -> u8 {
        self.command(0x9401, &[2, if tcp {1} else {2}, if tcp {6} else {17}, 0]);
        self.message().1[2]
    }
    fn bind(&mut self, sd: u8, port: u16) {
        let [a,b] = port.to_be_bytes();
        self.command(0x9404, &[0,0,sd,0x20,a,b,0,0,0,0,0,0]);
        self.reply(0x1404, 0);
    }
    fn exchange(&mut self, ports: &mut u::Ports, mock: &mut Mock) -> bool {
        let mut frame = [0; udpframe::MAX];
        loop {
            let n = self.n.take_frame(&mut frame); if n == 0 { break; }
            assert_eq!(u::FROM_GUEST.push(&frame[..n]), n);
        }
        let moved = ports.step(mock);
        while u::TO_GUEST.len() >= udpframe::HEADER {
            u::TO_GUEST.pop(&mut frame[..udpframe::HEADER]);
            let h = Header::decode(&frame).unwrap();
            let n = h.len as usize;
            assert_eq!(u::TO_GUEST.pop(&mut frame[udpframe::HEADER..udpframe::HEADER+n]), n);
            self.n.feed(self.now, h, &frame[udpframe::HEADER..udpframe::HEADER+n]);
        }
        moved
    }
}

#[derive(Default)]
struct Mock {
    listen: [[u16;IFACES]; SLOTS],
    established: [[bool;IFACES]; SLOTS],
    waiting: VecDeque<(usize, [u8;4], u16)>,
    input: [[VecDeque<u8>;IFACES]; SLOTS],
    output: Vec<(usize, Vec<u8>)>,
    eof: bool,
    full: bool,
    send_attempts: usize,
    query: Option<String>,
    resolved: Option<Result<[u8;4],SendError>>,
    no_dns: bool,
    cancelled: usize,
}
impl Udp for Mock {
    fn has(&self, _: usize) -> bool { true }
    fn bind(&mut self, _: usize, _: usize, _: u16) -> bool { true }
    fn close(&mut self, _: usize, _: usize) {}
    fn send(&mut self, _: usize, _: usize, _: [u8;4], _: u16, _: &[u8]) -> Result<(), SendError> { Ok(()) }
    fn recv(&mut self, _: usize, _: usize, _: &mut [u8]) -> Option<(usize,[u8;4],u16)> { None }
}
impl Tcp for Mock {
    fn tcp_listen(&mut self, k: usize, i: usize, port: u16) -> bool { self.listen[k][i] = port; true }
    fn tcp_accept(&mut self, _: usize, i: usize, child: usize, _: u16) -> Option<([u8;4],u16)> {
        if self.waiting.front()?.0 != i { return None; }
        let (_,ip,port) = self.waiting.pop_front()?;
        self.established[child][i] = true;
        Some((ip,port))
    }
    fn tcp_ready(&mut self, k: usize, i: usize) -> u16 {
        if self.established[k][i] {
            (if !self.input[k][i].is_empty() || self.eof {g::READABLE} else {0}) | if self.full {0} else {g::WRITABLE}
        } else if self.listen[k][i] != 0 && self.waiting.iter().any(|c| c.0 == i) { g::READABLE } else {0}
    }
    fn tcp_recv(&mut self, k: usize, i: usize, out: &mut [u8]) -> Result<Option<usize>, SendError> {
        let n = out.len().min(self.input[k][i].len());
        for b in &mut out[..n] { *b = self.input[k][i].pop_front().unwrap(); }
        Ok(if n > 0 || self.eof { Some(n) } else { None })
    }
    fn tcp_send(&mut self, _: usize, i: usize, bytes: &[u8]) -> Result<usize, SendError> {
        self.send_attempts += 1;
        if self.full { return Err(SendError::Full); }
        let n = bytes.len().min(2); // Exercise partial smoltcp writes.
        self.output.push((i,bytes[..n].to_vec())); Ok(n)
    }
    fn tcp_close(&mut self, k: usize, i: usize) { self.listen[k][i] = 0; self.established[k][i] = false; }
}
impl bcm2710_net::guest_dns::Dns for Mock {
    fn dns_start(&mut self, name: &str) -> Result<(),SendError> {
        if self.no_dns { return Err(SendError::Invalid); }
        self.query=Some(name.into()); Ok(())
    }
    fn dns_result(&mut self) -> Option<Result<[u8;4],SendError>> { self.resolved.take() }
    fn dns_cancel(&mut self) { self.query=None; self.resolved=None; self.cancelled+=1; }
}

#[test]
fn tcp_accept_echo_backpressure_eof_and_close_through_the_real_bridge() {
    let mut r = Radio::new(); let mut p = u::Ports::new(); let mut m = Mock::default();
    let listener = r.socket(true); r.bind(listener, 41000);
    // bind alone never opens a UDP socket for a TCP descriptor.
    let mut scratch = [0;udpframe::MAX]; assert_eq!(r.n.take_frame(&mut scratch),0);
    r.command(0x9405, &[listener,4,0,0]);
    r.exchange(&mut p,&mut m); r.reply(0x1405,0);
    assert_eq!(m.listen[0], [41000;IFACES]);
    r.command(0x9403, &[listener,2,0,0]); r.reply(0x1403,0);
    r.exchange(&mut p,&mut m);
    assert_eq!(r.n.next_event_ns(),None,"idle accept has no polling deadline");
    m.waiting.push_back((1,[192,168,1,208],50123));
    r.exchange(&mut p,&mut m);
    let (op,a) = r.message(); assert_eq!(op,0x1003);
    let child = i16::from_le_bytes([a[0],a[1]]) as u8;
    assert_ne!(child,listener); assert_eq!(a[2],listener); assert_eq!(a[3],2);
    assert_eq!(&a[4..6],&50123u16.to_be_bytes()); assert_eq!(&a[8..12],&[192,168,1,208]);
    assert_eq!(m.listen[0],[41000;IFACES],"listener remains armed");
    let [mask0,mask1]=(1u16<<child).to_le_bytes();
    r.command(0x9407,&[16,1,0,0,mask0,mask1,0,0,255,255,255,255]);
    r.reply(0x1407,0);
    r.command(0x940a,&[3,0,child,0]); r.exchange(&mut p,&mut m);
    assert_eq!(r.n.next_event_ns(),None,"idle stream receive has no polling deadline");
    m.input[1][1].extend(b"hello"); r.exchange(&mut p,&mut m);
    let a = r.reply(0x100a,3); assert_eq!(&a[4..7],b"hel");
    let a = r.reply(0x1007,1);
    assert_eq!(&a[4..6],&[mask0,mask1],"host data wakes the waiting read select");
    r.command(0x940a,&[8,0,child,0]); r.exchange(&mut p,&mut m);
    let a = r.reply(0x100a,2); assert_eq!(&a[4..6],b"lo");
    // No stale readable flag after draining, and MSG_DONTWAIT is honored.
    r.command(0x940a,&[8,0,child,8]); r.reply(0x100a,-11);
    r.command(0x940c,&[5,0,child,0,b'h',b'e',b'l',b'l',b'o']);
    m.full = true; r.exchange(&mut p,&mut m);
    let attempts = m.send_attempts; r.exchange(&mut p,&mut m);
    assert_eq!(m.send_attempts,attempts+1,"one attempt per network pass");
    m.full = false;
    for _ in 0..3 { r.exchange(&mut p,&mut m); }
    assert_eq!(m.output.iter().flat_map(|(_,d)| d.iter().copied()).collect::<Vec<_>>(),b"hello");
    assert!(m.output.iter().all(|(i,_)| *i==1),"reply stays on the accepted interface");
    // Closing a listener leaves its accepted stream alive.
    r.command(0x9402,&[listener,0,0,0]); r.reply(0x1402,0); r.exchange(&mut p,&mut m);
    assert_eq!(m.listen[0],[0;IFACES]); assert!(m.established[1][1]);
    r.command(0x940a,&[8,0,child,0]); r.exchange(&mut p,&mut m);
    m.eof = true; r.exchange(&mut p,&mut m); r.reply(0x100a,0);
    r.command(0x9402,&[child,0,0,0]); r.reply(0x1402,0); r.exchange(&mut p,&mut m);
    assert!(!m.established[1][1]);
    // Both socket types refuse hv-owned ports before any host bind.
    for tcp in [false,true] { for port in [7300u16,7302,7305,7307] {
        let sd=r.socket(tcp); let [a,b]=port.to_be_bytes();
        r.command(0x9404,&[0,0,sd,0x20,a,b,0,0,0,0,0,0]); r.reply(0x1404,-13);
    }}
    assert_eq!(r.n.take_frame(&mut scratch),0);
    assert!(!r.exchange(&mut p,&mut m));
    assert_eq!(r.n.next_event_ns(),None);
    dns_query_success_failure_and_reset(&mut r,&mut p,&mut m);
}

fn dns_query_success_failure_and_reset(r: &mut Radio, p: &mut u::Ports, m: &mut Mock) {
    let name=b"ntp.nict.jp";
    let mut body=(name.len() as u16).to_le_bytes().to_vec(); body.extend([2,0]); body.extend(name);
    r.command(0x9c20,&body); r.reply(0x1c20,0);
    r.exchange(p,m); assert_eq!(m.query.as_deref(),Some("ntp.nict.jp"));
    assert_eq!(r.n.next_event_ns(),None,"DNS waits for a host result");
    m.resolved=Some(Ok([203,0,113,42])); r.exchange(p,m);
    let a=r.reply(0x1820,0); assert_eq!(&a[4..8],&[42,113,0,203],"DNS returns an IPv4 number in host byte order");
    r.command(0x9c20,&body); r.reply(0x1c20,0); r.exchange(p,m);
    m.resolved=Some(Err(SendError::Invalid)); r.exchange(p,m); r.reply(0x1820,-161);
    // A host without a resolver fails at once, rather than hanging the driver.
    m.no_dns=true;
    r.command(0x9c20,&body); r.reply(0x1c20,0); r.exchange(p,m); r.reply(0x1820,-161);
    m.no_dns=false;
    let lan=r.n.net.lan.take();
    r.command(0x9c20,&body); r.reply(0x1c20,0); r.reply(0x1820,-161);
    assert!(!r.exchange(p,m)); r.n.set_lan(lan);
    r.command(0x9c20,&body); r.reply(0x1c20,0); r.exchange(p,m);
    r.n.pins(r.now,false,true); r.exchange(p,m);
    assert_eq!(m.cancelled,1,"hibernate cancels the host query");
    assert_eq!(r.n.next_event_ns(),None);
    // A late readiness event for the first listener must not wake a
    // descriptor reused after the module has restarted.
    r.n.pins(r.now,true,true); r.message();
    let sd=r.socket(true); assert_eq!(sd,1);
    r.n.feed(r.now,Header {kind:g::READY,len:0,port:1,peer:[0;4],peer_port:g::READABLE},&[]);
    r.command(0x9407,&[16,1,0,0,2,0,0,0,255,255,255,255]); r.reply(0x1407,0);
    assert_eq!(r.n.next_event_ns(),None,"stale token cannot wake the new socket");
}
