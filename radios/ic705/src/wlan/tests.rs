//! The NWP against a host that reads and writes as 705E140's driver does
//! (its header read at 0x202531bc, its transfers at 0x202515ac): bytes in
//! and out one at a time, the interrupt as the only signal to read.

extern crate std;
use super::*;
use std::vec::Vec;

/// The host's side: the wire, a clock, and the interrupt edges it has seen.
struct Host {
    n: Nwp,
    t: u64,
    edges: u32,
    last_irq: bool,
}

/// The driver's sync test (0x202532cc): bits 7, 15 and 31 masked, and
/// with bit 2 clear a plain match.
fn is_sync(w: u32) -> bool {
    w & 0x7fff_7f7f == N2H_SYNC & 0x7fff_7f7f && w & 4 == 0
}

impl Host {
    fn new() -> Host {
        Host { n: Nwp::new(), t: 1_000_000, edges: 0, last_irq: false }
    }

    fn watch(&mut self) {
        let irq = self.n.irq();
        if irq && !self.last_irq {
            self.edges += 1;
        }
        self.last_irq = irq;
    }

    /// One byte each way, a microsecond apart.
    fn xfer(&mut self, mosi: u8) -> u8 {
        self.t += 1_000;
        self.n.step(self.t);
        let b = self.n.byte(self.t, mosi);
        self.watch();
        b
    }

    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.xfer(b);
        }
    }

    fn read(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.xfer(0xff)).collect()
    }

    /// Time passes with no traffic: every event the model asks for.
    fn idle(&mut self, until: u64) {
        while let Some(t) = self.n.next_event_ns().filter(|&t| t <= until) {
            self.t = self.t.max(t);
            self.n.step(self.t);
            self.watch();
        }
        self.t = self.t.max(until);
        self.n.step(self.t);
        self.watch();
    }

    /// Wait (at most `limit` ns) for the interrupt, as the driver's
    /// semaphore does.
    fn wait_irq(&mut self, limit: u64) -> bool {
        let end = self.t + limit;
        while !self.n.irq() {
            match self.n.next_event_ns() {
                Some(t) if t <= end => {
                    self.t = self.t.max(t);
                    self.n.step(self.t);
                    self.watch();
                }
                _ => return false,
            }
        }
        true
    }

    fn command(&mut self, op: u16, desc: &[u8]) {
        let padded = (desc.len() + 3) & !3;
        let mut f = Vec::new();
        f.extend_from_slice(&H2N_SYNC.to_le_bytes());
        f.extend_from_slice(&op.to_le_bytes());
        f.extend_from_slice(&(padded as u16).to_le_bytes());
        f.extend_from_slice(desc);
        f.resize(8 + padded, 0);
        self.write(&f);
    }

    /// The driver's message read: CNYS, 8 bytes, skip idle halves, find
    /// the sync in the window, keep the word after it, skip a doubled
    /// sync, the 8-byte header, then `args` bytes (None: as the length
    /// says, as for an async event). (opcode, header, arguments).
    fn message(&mut self, args: Option<usize>) -> (u16, [u8; 8], Vec<u8>) {
        assert!(self.wait_irq(1_000_000_000), "an interrupt for the message");
        self.write(&CNYS.to_le_bytes());
        assert!(!self.n.irq(), "the line drops when the host asks for the message");
        let mut buf = [0u8; 12];
        buf[..8].copy_from_slice(&self.read(8));
        let mut spins = 0;
        while buf[0..4] == buf[4..8] {
            let w = self.read(4);
            buf[4..8].copy_from_slice(&w);
            spins += 1;
            assert!(spins < 100, "idle fill for ever");
        }
        let mut found = false;
        for _ in 0..10 {
            for s in 0..=4usize {
                let w = u32::from_le_bytes(buf[s..s + 4].try_into().unwrap());
                if is_sync(w) {
                    let mut next = [0u8; 4];
                    for (i, x) in next.iter_mut().enumerate() {
                        *x = buf.get(s + 4 + i).copied().unwrap_or(0);
                    }
                    buf[0..4].copy_from_slice(&next);
                    if s > 0 {
                        let more = self.read(s);
                        buf[4 - s..4].copy_from_slice(&more);
                    }
                    found = true;
                    break;
                }
            }
            if found {
                break;
            }
            buf.copy_within(4..8, 0);
            let w = self.read(4);
            buf[4..8].copy_from_slice(&w);
        }
        assert!(found, "the sync in the stream");
        while is_sync(u32::from_le_bytes(buf[0..4].try_into().unwrap())) {
            let w = self.read(4);
            buf[0..4].copy_from_slice(&w);
        }
        let op = u16::from_le_bytes([buf[0], buf[1]]);
        let len = u16::from_le_bytes([buf[2], buf[3]]) as usize;
        let hdr: [u8; 8] = self.read(8).try_into().unwrap();
        let n = args.unwrap_or(len - 8);
        assert!(len >= 8 + n, "opcode {op:#06x}: length {len} for {n} argument bytes");
        let a = self.read(n);
        (op, hdr, a)
    }

    /// nHIB low then high, as sl_Start does around registering its
    /// interrupt (sl_DeviceDisable, then sl_DeviceEnable).
    fn start(&mut self) {
        self.n.pins(self.t, false, true);
        self.t += 10_000_000;
        self.n.pins(self.t, true, true);
    }
}

#[test]
fn nothing_boots_until_sl_start_makes_an_nhib_edge() {
    let mut h = Host::new();
    // Pins high from reset, as the GPIO starts them: no edge, no boot.
    h.idle(2_000_000_000);
    assert!(!h.n.running());
    assert_eq!((h.edges, h.n.next_event_ns()), (0, None));
    // And the module answers nothing while off.
    assert_eq!(h.read(8), [0; 8]);
    h.start();
    assert!(h.n.running());
    let booted = h.t;
    assert!(h.wait_irq(BOOT_NS * 2));
    assert!(h.t >= booted + BOOT_NS, "INIT_COMPLETE after the boot time");
    let (op, hdr, a) = h.message(Some(12));
    assert_eq!(op, OP_INIT_COMPLETE);
    assert_eq!(hdr[0], TX_POOL, "flow-control credit");
    assert_eq!(hdr[1], 0, "DevStatus: not connected");
    assert_eq!(u32::from_le_bytes(a[0..4].try_into().unwrap()) & 0xf, ROLE_STATION);
    assert_eq!(h.edges, 1);
    // Booted and answered: nothing more is due.
    assert_eq!(h.n.next_event_ns(), None);
}

#[test]
fn the_version_is_the_one_705e140_checks() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    // Status, DeviceSetId 1, Option 12, ConfigLen 20.
    h.command(OP_DEVICE_GET, &[0, 0, 1, 0, 12, 0, 20, 0]);
    let (op, _, a) = h.message(Some(8));
    assert_eq!(op, 0x0466);
    assert_eq!(&a[0..2], [0, 0], "status 0");
    assert_eq!(u16::from_le_bytes([a[6], a[7]]), 20, "ConfigLen");
    // The payload as the driver reads it: the length's remainder.
    let v = h.read(20);
    assert_eq!(&v[4..8], &FW_VERSION);
    assert_eq!(&v[8..12], &PHY_VERSION);
    assert_eq!(&v[12..16], &NWP_VERSION);
    assert_eq!(&v[4..16], &[2, 0, 0, 0, 2, 2, 0, 7, 3, 17, 0, 4]);
    assert_eq!(h.n.stats.version_reads, 1);
    // Another device get is answered, without a payload.
    h.command(OP_DEVICE_GET, &[0, 0, 1, 0, 11, 0, 8, 0]);
    let (op, _, a) = h.message(None);
    assert_eq!((op, a.len(), &a[6..8]), (0x0466, 8, &[0u8, 0][..]));
}

/// Command 21's sequence as the facts sheet lists it (§3.2), then the
/// stop: every command answered with its opcode less bit 15 and a zero
/// status, the stop by its response and then the STOP event, each with
/// its own edge. Then nHIB low, and nothing happens again.
#[test]
fn the_start_sequence_is_answered_and_the_module_stops() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    let cmds: &[(u16, &[u8], usize)] = &[
        (0x8cb5, &[1, 0, 9, 0, 2, 0, 0, 0, b'G', b'B', 0, 0], 4),
        (0x8433, &[0, 0, 2, 0, 0, 0, 6, 0], 8),
        (0x8432, &[0, 0, 7, 0, 1, 0, 0, 0], 4),
        (0x9c27, &[0, 0, 0, 0, 0, 0, 4, 0], 8),
        (0x9c0b, &[0, 0, 0, 0, 4, 0, 0, 0, 1, 0, 0, 0], 4),
        (0x9c0a, &[1, 0, 0, 0], 4),
        (0x8c86, &[1, 0, 0, 0], 4),
        (0x8c86, &[0, 0, 0, 0], 4),
        (0x8c86, &[2, 0, 0, 0], 4),
    ];
    for &(op, desc, rx) in cmds {
        h.command(op, desc);
        let (r, hdr, a) = h.message(Some(rx));
        assert_eq!(r, op & 0x7fff, "response to {op:#06x}");
        assert_eq!(hdr[0], TX_POOL);
        assert!(a.iter().all(|&b| b == 0), "{op:#06x}: success");
    }
    let edges = h.edges;
    h.command(OP_STOP, &[0x0a, 0, 0, 0]);
    let (r, _, a) = h.message(Some(4));
    assert_eq!((r, a.as_slice()), (0x0473, &[0u8; 4][..]));
    let (r, _, a) = h.message(None);
    assert_eq!((r, a.as_slice()), (OP_STOP_EVENT, &[0u8; 4][..]));
    assert_eq!(h.edges, edges + 2, "one edge a message");
    h.n.pins(h.t, false, true);
    assert!(!h.n.running());
    h.idle(h.t + 10_000_000_000);
    assert_eq!((h.edges, h.n.next_event_ns()), (edges + 2, None));
    assert_eq!(h.n.stats.commands as usize, cmds.len() + 1);
    // And it starts again, as command 21's loop and the restart do.
    h.start();
    let (r, _, _) = h.message(Some(12));
    assert_eq!(r, OP_INIT_COMPLETE);
}

/// The second of two waiting messages gets its edge only once the first
/// has been read to its end, never while the host is still in it.
#[test]
fn the_next_message_waits_for_the_last_to_be_read() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    h.command(OP_STOP, &[0; 4]);
    assert!(h.wait_irq(1_000_000));
    h.write(&CNYS.to_le_bytes());
    assert!(!h.n.irq());
    // Part way through the response: no new edge, however long.
    h.read(12);
    h.idle(h.t + 1_000_000);
    assert!(!h.n.irq(), "held while the first is read");
    h.read(8);
    h.idle(h.t + TURN_NS);
    assert!(h.n.irq(), "the STOP event's edge after the response's last byte");
    let (r, _, _) = h.message(None);
    assert_eq!(r, OP_STOP_EVENT);
}

/// A message the host abandons does not hold the queue for ever.
#[test]
fn an_abandoned_read_releases_the_next_message() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    h.command(OP_STOP, &[0; 4]);
    assert!(h.wait_irq(1_000_000));
    h.write(&CNYS.to_le_bytes());
    h.read(4);
    assert!(h.wait_irq(2 * READ_LIMIT_NS), "the next edge after the limit");
    let (r, _, _) = h.message(None);
    assert_eq!(r, OP_STOP_EVENT);
}

/// Commands without an immediate response (sendto, recvfrom) get none;
/// one the table does not know gets a 4-byte status.
#[test]
fn commands_without_a_response_get_none() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    // A blocking UDP socket (descriptor 1): its recvfrom waits for data.
    h.command(0x9401, &[2, 2, 17, 0]);
    assert_eq!(h.message(Some(4)).2[2], 1);
    h.command(0x940d, &[4, 0, 1, 0x20, 0xc3, 0x51, 0, 0, 1, 2, 3, 4, 0xde, 0xad, 0xbe, 0xef]);
    h.command(0x940b, &[0, 8, 1, 0]);
    assert!(!h.wait_irq(100_000_000));
    h.command(0x8cff, &[0; 4]);
    let (r, _, a) = h.message(None);
    assert_eq!((r, a.len()), (0x0cff, 4));
}

/// A command's bytes may contain the read request's pattern: inside a
/// command it is data.
#[test]
fn a_command_body_is_never_taken_for_a_sync() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    let mut d = Vec::new();
    d.extend_from_slice(&CNYS.to_le_bytes());
    d.extend_from_slice(&H2N_SYNC.to_le_bytes());
    h.command(0x8cb5, &d);
    let (r, _, _) = h.message(Some(4));
    assert_eq!(r, 0x0cb5);
    assert_eq!(h.n.stats.commands, 1);
}

/// What the idle radio costs: once the manager has stopped the module, the
/// model asks for no time and costs nothing per access, because there are
/// none.
#[test]
fn idle_costs_no_events() {
    let mut h = Host::new();
    h.start();
    h.message(Some(12));
    h.command(OP_STOP, &[0; 4]);
    h.message(Some(4));
    h.message(None);
    h.n.pins(h.t, false, true);
    let mut events = 0;
    let end = h.t + 60_000_000_000;
    while let Some(t) = h.n.next_event_ns().filter(|&t| t <= end) {
        h.t = t;
        h.n.step(t);
        events += 1;
        assert!(events < 10);
    }
    assert_eq!(events, 0);
}

// ---- stage 2: the station and the sockets (sock.rs) ----------------------

use hv_core::udpframe::{self, Header};

const PI: [u8; 4] = [192, 168, 1, 144];
const CLIENT: [u8; 4] = [192, 168, 1, 208];

fn lan() -> Lan {
    Lan { ip: PI, mask: [255, 255, 255, 0], gateway: [192, 168, 1, 1], dns: [192, 168, 1, 1] }
}

impl Host {
    fn booted() -> Host {
        let mut h = Host::new();
        h.start();
        h.message(Some(12));
        h
    }
    fn frames(&mut self) -> Vec<(Header, Vec<u8>)> {
        let mut v = Vec::new();
        let mut b = [0u8; udpframe::MAX];
        loop {
            let n = self.n.take_frame(&mut b);
            if n == 0 {
                return v;
            }
            let h = Header::decode(&b[..n]).unwrap();
            v.push((h, b[udpframe::HEADER..n].to_vec()));
        }
    }
    fn socket(&mut self) -> u8 {
        self.command(0x9401, &[2, 2, 17, 0]);
        let (r, _, a) = self.message(Some(4));
        assert_eq!(r, 0x1401);
        a[2]
    }
    /// bind: LenOrPadding, Sd, family << 4, port (network order), pad,
    /// address as in memory.
    fn bind(&mut self, sd: u8, port: u16, addr: [u8; 4]) {
        let p = port.to_be_bytes();
        self.command(0x9404, &[0, 0, sd, 0x20, p[0], p[1], 0, 0, addr[0], addr[1], addr[2], addr[3]]);
        let (r, _, a) = self.message(Some(4));
        assert_eq!((r, a[0], a[2]), (0x1404, 0, sd));
    }
    fn select(&mut self, read: u16, write: u16, usec_1024: u16, sec: u16) {
        let (r, w, u, s) = (read.to_le_bytes(), write.to_le_bytes(), usec_1024.to_le_bytes(), sec.to_le_bytes());
        self.command(0x9407, &[16, read.count_ones() as u8, write.count_ones() as u8, 0, r[0], r[1], w[0], w[1], u[0], u[1], s[0], s[1]]);
        let (op, _, _) = self.message(Some(4));
        assert_eq!(op, 0x1407);
    }
    fn sendto(&mut self, sd: u8, addr: [u8; 4], port: u16, data: &[u8]) {
        let (l, p) = ((data.len() as u16).to_le_bytes(), port.to_be_bytes());
        let mut d = std::vec![l[0], l[1], sd, 0x20, p[0], p[1], 0, 0, addr[0], addr[1], addr[2], addr[3]];
        d.extend_from_slice(data);
        self.command(0x940d, &d);
    }
    fn feed(&mut self, port: u16, peer: [u8; 4], peer_port: u16, data: &[u8]) {
        let h = Header { kind: udpframe::RECV, len: data.len() as u16, port, peer, peer_port };
        self.n.feed(self.t, h, data);
        self.watch();
    }
}

/// With the board's address, a connect is answered with the connected
/// event and the address as TI's events carry it (the number, LE), and
/// every later header says connected.
#[test]
fn a_station_connect_reports_the_pis_address() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    h.command(0x8c80, &[0; 8]);
    let (r, hdr, _) = h.message(Some(4));
    assert_eq!(r, 0x0c80);
    assert_eq!(hdr[1] & 1, 1, "DevStatus: connected");
    let (r, _, a) = h.message(None);
    assert_eq!(r, sock::OP_CONNECTED);
    assert_eq!(&a[1..1 + a[0] as usize], b"icom-hv");
    let (r, _, a) = h.message(None);
    assert_eq!(r, sock::OP_IPV4_ACQUIRED);
    assert_eq!(&a[0..4], &[144, 1, 168, 192], "192.168.1.144 as a number");
    assert_eq!(h.n.stats.connects, 1);
}

/// Without an address nothing connects (stage 1's radio); the connect
/// waits, and happens when the address comes.
#[test]
fn a_connect_waits_for_the_address() {
    let mut h = Host::booted();
    h.command(0x8c80, &[0; 8]);
    let (_, hdr, _) = h.message(Some(4));
    assert_eq!(hdr[1] & 1, 0);
    assert!(!h.wait_irq(100_000_000), "no events without an address");
    h.n.set_lan(Some(lan()));
    h.n.step(h.t);
    assert_eq!(h.message(None).0, sock::OP_CONNECTED);
    assert_eq!(h.message(None).0, sock::OP_IPV4_ACQUIRED);
}

/// A stored profile and the auto-connect policy connect, and again after
/// every restart, as a real module does.
#[test]
fn a_profile_and_auto_policy_connect_after_each_restart() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    h.command(0x8c83, &[0; 16]);
    h.message(Some(4));
    h.command(0x8c86, &[0x10, 0, 1, 0]);
    h.message(Some(4));
    assert_eq!(h.message(None).0, sock::OP_CONNECTED);
    assert_eq!(h.message(None).0, sock::OP_IPV4_ACQUIRED);
    h.start();
    assert_eq!(h.message(Some(12)).0, OP_INIT_COMPLETE);
    assert_eq!(h.message(None).0, sock::OP_CONNECTED);
    assert_eq!(h.n.stats.connects, 2);
}

/// The RS-BA1 server's control socket end to end: bound on the host, a
/// select that a datagram answers, the datagram read with its peer, the
/// reply sent to that peer, and the port closed on the host with the
/// socket.
#[test]
fn a_udp_socket_carries_a_datagram_each_way() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    let sd = h.socket();
    h.bind(sd, 50001, [0; 4]);
    let f = h.frames();
    assert_eq!(f.len(), 1);
    assert_eq!((f[0].0.kind, f[0].0.port), (udpframe::BIND, 50001));
    // Select for reading, 2 s.
    h.select(1 << sd, 0, 0, 2);
    assert!(!h.wait_irq(100_000_000), "nothing to read yet");
    let are_you_there = [0x10, 0, 0, 0, 3, 0, 0, 0, 0xa1, 0xb2, 0xc3, 0xd4, 0, 0, 0, 0];
    h.feed(50001, CLIENT, 50123, &are_you_there);
    let (r, _, a) = h.message(None);
    assert_eq!(r, sock::OP_SELECT_ASYNC);
    assert_eq!((u16::from_le_bytes([a[0], a[1]]), a[2], u16::from_le_bytes([a[4], a[5]])), (1, 1, 1 << sd));
    // recvfrom: max 2000.
    h.command(0x940b, &[0xd0, 0x07, sd, 0]);
    let (r, _, a) = h.message(None);
    assert_eq!(r, sock::OP_RECVFROM_ASYNC);
    assert_eq!(i16::from_le_bytes([a[0], a[1]]), 16);
    assert_eq!(a[2], sd);
    assert_eq!(a[3], 2, "the family, AF_INET, unshifted");
    assert_eq!(u16::from_be_bytes([a[4], a[5]]), 50123, "the port in network order");
    assert_eq!(&a[8..12], &CLIENT, "the address as it lies in memory");
    assert_eq!(&a[12..28], &are_you_there);
    // The reply, to the address and port as the firmware read them.
    h.sendto(sd, CLIENT, 50123, &[0x10, 0, 0, 0, 4, 0, 0, 0]);
    let f = h.frames();
    assert_eq!(f.len(), 1);
    assert_eq!(f[0].0, Header { kind: udpframe::SEND, len: 8, port: 50001, peer: CLIENT, peer_port: 50123 });
    assert_eq!(f[0].1, [0x10, 0, 0, 0, 4, 0, 0, 0]);
    h.command(0x9402, &[sd, 0, 0, 0]);
    assert_eq!(h.message(Some(4)).0, 0x1402);
    let f = h.frames();
    assert_eq!((f[0].0.kind, f[0].0.port), (udpframe::UNBIND, 50001));
    assert_eq!(h.n.stats.received, 1);
}

/// TI's multi-threaded select: a control socket on 127.0.0.1, which
/// another task's sendto wakes. Loopback never reaches the host.
#[test]
fn the_select_control_socket_works_on_loopback() {
    let mut h = Host::booted();
    let ctrl = h.socket();
    h.bind(ctrl, 3632, [127, 0, 0, 1]);
    let other = h.socket();
    h.select(1 << ctrl, 0, 0xffff, 0xffff);
    assert!(!h.wait_irq(1_000_000_000), "no timeout: waits");
    h.sendto(other, [127, 0, 0, 1], 3632, &[1]);
    let (r, _, a) = h.message(None);
    assert_eq!(r, sock::OP_SELECT_ASYNC);
    assert_eq!(u16::from_le_bytes([a[4], a[5]]), 1 << ctrl);
    h.command(0x940b, &[16, 0, ctrl, 0]);
    let (_, _, a) = h.message(None);
    assert_eq!((i16::from_le_bytes([a[0], a[1]]), a[12]), (1, 1));
    assert!(h.frames().is_empty(), "nothing for the host");
    assert_eq!(h.n.stats.loopback, 1);
}

/// A select's timeout, (tv_sec, tv_usec >> 10), answers with nothing
/// ready; a non-blocking recvfrom with nothing answers EAGAIN.
#[test]
fn select_times_out_and_nonblocking_recvfrom_says_eagain() {
    let mut h = Host::booted();
    let sd = h.socket();
    h.bind(sd, 50002, [0; 4]);
    let t0 = h.t;
    // 100 ms: tv_usec 100,000 >> 10 = 97.
    h.select(1 << sd, 0, 97, 0);
    let (r, _, a) = h.message(None);
    assert_eq!((r, &a[..]), (sock::OP_SELECT_ASYNC, &[0u8; 8][..]));
    let waited = h.t - t0;
    assert!((99_000_000..110_000_000).contains(&waited), "{waited} ns");
    // SO_NONBLOCKING on.
    h.command(0x9408, &[sd, 1, 24, 4, 1, 0, 0, 0]);
    h.message(Some(4));
    h.command(0x940b, &[0, 8, sd, 0]);
    let (r, _, a) = h.message(Some(12));
    assert_eq!((r, i16::from_le_bytes([a[0], a[1]])), (sock::OP_RECVFROM_ASYNC, -11));
    // And a blocking socket's recvfrom asked with MSG_DONTWAIT (8).
    let b = h.socket();
    h.command(0x940b, &[0, 8, b, 8]);
    let (r, _, a) = h.message(Some(12));
    assert_eq!((r, i16::from_le_bytes([a[0], a[1]])), (sock::OP_RECVFROM_ASYNC, -11));
}

/// The module going down closes its ports on the host, and the
/// connection with it.
#[test]
fn hibernate_closes_the_hosts_ports() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    let a = h.socket();
    h.bind(a, 50001, [0; 4]);
    let b = h.socket();
    h.bind(b, 50002, [0; 4]);
    h.frames();
    h.n.pins(h.t, false, true);
    let f = h.frames();
    let closed: Vec<u16> = f.iter().filter(|(x, _)| x.kind == udpframe::UNBIND).map(|(x, _)| x.port).collect();
    assert_eq!(closed, [50001, 50002]);
    assert!(!h.n.net.connected);
    // A datagram for a port no longer open is dropped.
    h.feed(50001, CLIENT, 1, b"late");
    assert_eq!(h.n.stats.received, 0);
}

/// A datagram the size of an audio packet goes through whole both ways.
#[test]
fn a_full_size_datagram_goes_through() {
    let mut h = Host::booted();
    let sd = h.socket();
    h.bind(sd, 50003, [0; 4]);
    h.frames();
    let big: Vec<u8> = (0..1388u32).map(|i| i as u8).collect();
    h.feed(50003, CLIENT, 50555, &big);
    h.command(0x940b, &[0xd0, 0x07, sd, 0]);
    let (_, _, a) = h.message(None);
    assert_eq!(&a[12..12 + big.len()], &big[..]);
    h.sendto(sd, CLIENT, 50555, &big);
    let f = h.frames();
    assert_eq!(f[0].1, big);
}

/// While a select waits with no timeout and nothing arrives, the model
/// asks for no time at all: the idle server costs nothing.
#[test]
fn an_idle_select_costs_no_events() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    let sd = h.socket();
    h.bind(sd, 50001, [0; 4]);
    h.select(1 << sd, 0, 0xffff, 0xffff);
    assert_eq!(h.n.next_event_ns(), None);
}

/// A socket nobody reads keeps only its share: the others still get theirs.
#[test]
fn an_unread_socket_cannot_starve_the_others() {
    let mut h = Host::booted();
    let audio = h.socket();
    h.bind(audio, 50003, [0; 4]);
    let control = h.socket();
    h.bind(control, 50001, [0; 4]);
    for k in 0..100u8 {
        h.feed(50003, CLIENT, 50003, &[k]);
    }
    h.feed(50001, CLIENT, 50001, b"pkt3");
    h.command(0x940b, &[16, 0, control, 0]);
    let (_, _, a) = h.message(None);
    assert_eq!(&a[12..16], b"pkt3");
    // The audio socket kept its newest.
    h.command(0x940b, &[16, 0, audio, 0]);
    let (_, _, a) = h.message(None);
    assert_eq!(a[12], 100 - sock::PER_SOCKET as u8);
    assert_eq!(h.n.net.overflowed, 100 - sock::PER_SOCKET as u32);
}

/// Manager command 41's role switch, configuration and two restarts.
/// Follow the firmware poller's IP-acquired gate before starting its
/// server sockets; AP must not need a fabricated station association.
#[test]
#[cfg(not(feature = "wifi-radio"))] // Legacy host-address AP; radio AP is tested in host/net/tests/wifi_radio.rs.
fn ap_role_switch_restarts_and_reaches_the_server_start_gate() {
    let mut h = Host::booted();
    h.n.set_lan(Some(lan()));
    h.command(0x8cb4, &[2, 0, 0, 0]);
    assert_eq!(h.message(Some(4)).0, 0x0cb4);
    h.command(OP_STOP, &[0; 4]);
    h.message(Some(4));
    h.message(Some(4));
    for pass in 0..2 {
        h.start();
        let (op, _, a) = h.message(Some(12));
        assert_eq!(op, OP_INIT_COMPLETE);
        assert_eq!(u32::from_le_bytes(a[..4].try_into().unwrap()), ROLE_AP);
        let (op, _, a) = h.message(None);
        assert_eq!(op, sock::OP_IPV4_ACQUIRED);
        assert_eq!(&a[..4], &[144, 1, 168, 192]);
        assert!(!h.wait_irq(100_000_000), "AP sends no STA-connected event");
        if pass == 0 {
            for option in [0, 6, 7, 4, 3, 26, 19, 11] {
                h.command(0x8cb5, &[0, 0, option, 0, 0, 0, 0, 0]);
                h.message(Some(4));
            }
            // A guest AP address is configuration, not a host alias.
            h.command(0x8432, &[0, 0, 8, 0, 4, 0, 16, 0, 1, 4, 168, 192]);
            h.message(Some(4));
        }
    }
    // This is the server-start boundary from the facts spec §3.4, not
    // execution of the proprietary server task itself.
    for port in [50001, 50002, 50003] {
        let sd = h.socket();
        h.bind(sd, port, [0; 4]);
    }
    assert_eq!(h.frames().iter().map(|(h, _)| h.port).collect::<Vec<_>>(), [50001, 50002, 50003]);
    h.command(0x8433, &[0, 0, 8, 0, 0, 0, 16, 0]);
    let (_, _, a) = h.message(None);
    assert_eq!(&a[4..6], &4u16.to_le_bytes());
    assert_eq!(&a[8..12], &[144, 1, 168, 192]);
    h.command(0x8cb4, &[0, 0, 0, 0]);
    h.message(Some(4));
    h.start();
    assert_eq!(&h.message(Some(12)).2[..4], &ROLE_STATION.to_le_bytes());
}

#[test]
#[cfg(not(feature = "wifi-radio"))] // wifi-radio must bootstrap before the final AP configuration arrives.
fn ap_waits_for_a_host_address_without_idle_events() {
    let mut h = Host::booted();
    h.command(0x8cb4, &[2, 0, 0, 0]);
    h.message(Some(4));
    h.start();
    h.message(Some(12));
    assert_eq!(h.n.next_event_ns(), None);
    h.n.set_lan(Some(lan()));
    h.n.step(h.t);
    assert_eq!(h.message(None).0, sock::OP_IPV4_ACQUIRED);
    assert_eq!(h.n.next_event_ns(), None);
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_preserves_partial_spi_headers_messages_socket_and_irq_deadlines() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes { fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) } }
    fn encode(n: &Nwp) -> Vec<u8> { let mut w=Bytes(Vec::new()); n.save(&mut w).unwrap(); w.0 }
    fn fork(h: &Host) -> Host {
        let saved=encode(&h.n); let mut n=Nwp::new(); n.load(&mut &saved[..]).unwrap();
        assert_eq!(encode(&n), saved);
        Host { n, t:h.t, edges:h.edges, last_irq:h.last_irq }
    }
    let mut a=Host::new(); a.start();
    let mut b=fork(&a); // Pending boot deadline, before the first interrupt.
    a.idle(a.t+20_000_000); b.idle(b.t+20_000_000);
    assert_eq!(encode(&a.n), encode(&b.n));
    a.write(&CNYS.to_le_bytes()); a.read(5); // Partly clocked output message.
    b=fork(&a);
    for _ in 0..100 { assert_eq!(a.xfer(0xff), b.xfer(0xff)); }
    a.write(&H2N_SYNC.to_le_bytes()); a.write(&0x9407u16.to_le_bytes());
    a.write(&8u16.to_le_bytes()); a.write(&[1,0,0]); // Partial descriptor.
    b=fork(&a);
    for byte in [0,0,0,0,0] { assert_eq!(a.xfer(byte), b.xfer(byte)); }
    a.idle(a.t+1_000_000_000); b.idle(b.t+1_000_000_000);
    for _ in 0..100 { assert_eq!(a.xfer(0xff), b.xfer(0xff)); }
    assert_eq!(a.edges,b.edges); assert_eq!(a.n.next_event_ns(), b.n.next_event_ns());
    assert_eq!(encode(&a.n), encode(&b.n));
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_preserves_bound_socket_datagrams_and_blocked_select() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes { fn bytes(&mut self,b:&[u8])->Result<()> { self.0.extend_from_slice(b); Ok(()) } }
    fn fork(h:&Host)->Host {
        let mut bytes=Bytes(Vec::new()); h.n.save(&mut bytes).unwrap();
        let mut n=Nwp::new(); n.load(&mut &bytes.0[..]).unwrap();
        Host {n,t:h.t,edges:h.edges,last_irq:h.last_irq}
    }
    let mut a=Host::booted(); a.n.set_lan(Some(lan()));
    let sd=a.socket(); a.bind(sd,50001,[0;4]); a.frames();
    a.select(1<<sd,0,0,2);
    let mut b=fork(&a);
    assert_eq!(a.n.next_event_ns(), b.n.next_event_ns());
    for h in [&mut a,&mut b] { h.feed(50001,CLIENT,50123,b"synthetic receive packet"); }
    assert_eq!(a.message(None),b.message(None));
    // The select completed but recvfrom has not consumed the pool entry.
    b=fork(&a);
    for h in [&mut a,&mut b] { h.command(0x940b,&[0xd0,0x07,sd,0]); }
    assert_eq!(a.message(None),b.message(None));
    assert_eq!(a.n.net.ports(),b.n.net.ports());
    assert_eq!(a.n.net.per_sd,b.n.net.per_sd);
}
