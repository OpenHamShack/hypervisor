//! TCP loopback through the production relay, timer cable and ETHER DMA.
//! The guest is a synthetic smoltcp listener obeying OHS's descriptor contract;
//! no firmware, credentials, physical NIC, radio or image-transfer operation.
#![cfg(feature = "ohs9700-relay")]
include!("support/settings_ethernet.rs");
#[path = "../../../hv/src/netlink_ether9700.rs"]
mod timer;
use bcm2710_net::{links, ohs9700_relay::{self as relay, Relay}};
use hv_core::mmio::{Ctx, Device, GuestMem, testkit::Ram};
use ic9700::{board::Board, lan::{Cable, GUEST}};
use rza1::map;
use smoltcp::iface::SocketHandle;
use std::sync::atomic::Ordering;
const BASE: u32 = 0x2000_0000;
const TX: u32 = BASE + 0x1000;
const RX: u32 = TX + 4*16;
const TX_DATA: u32 = BASE + 0x2000;
const RX_DATA: u32 = BASE + 0x4000;
const MAC: [u8; 6] = [2, 0x12, 0x34, 0x56, 0x78, 0x9a];
const TOKEN: &[u8] = b"invented-loopback-token\n";
// k=0 console, k=1 loader, k=2 skin (17302 -> guest 9702, added 12 Dec 2026
// alongside the other two pairs). The skin pair gets its own token, like
// the console, so this exercises bytes flowing both ways on it specifically
// rather than reusing the loader's banner-only shape.
const SKIN_TOKEN: &[u8] = b"invented-skin-token\n";
const BANNERS: [&[u8]; 3] =
    [b"Receive only. Type help for commands.\n", b"OHS-SIGNED-RAM 1\n", b"OHS-SKIN 2\n"];

struct Loopback {
    host_nic: Nic, client_nic: Nic, guest_nic: Nic,
    host_iface: Interface, client_iface: Interface, guest_iface: Interface,
    host: SocketSet<'static>, client: SocketSet<'static>, guest: SocketSet<'static>,
    clients: [SocketHandle; 3], listeners: [SocketHandle; 3],
    relay: Relay, board: Board, mem: Ram, cable: Cable,
    rx: u32, tx: u32, time: i64, sent: [bool; 3], banners: [u32; 3],
}
fn sockets() -> SocketSet<'static> {
    let storage = Box::leak(Box::new([const { SocketStorage::EMPTY }; 4]));
    SocketSet::new(&mut storage[..])
}
impl Loopback {
    fn new() -> Self {
        let ab = Frames::default(); let ba = Frames::default();
        let mut host_nic = Nic { rx: ba.clone(), tx: ab.clone() };
        let mut client_nic = Nic { rx: ab, tx: ba };
        let mut guest_nic = Nic { rx: Frames::default(), tx: Frames::default() };
        let host_iface = interface(&mut host_nic, 1);
        let client_iface = interface(&mut client_nic, 2);
        let config = Config::new(HardwareAddress::Ethernet(EthernetAddress(MAC)));
        let mut guest_iface = Interface::new(config, &mut guest_nic, Instant::from_millis(0));
        guest_iface.update_ip_addrs(|a| a.push(IpCidr::new(Ipv4Address::from(GUEST).into(), 24)).unwrap());
        let mut host = sockets(); let mut client = sockets(); let mut guest = sockets();
        let host_console = host.add(socket(4096));
        let host_loader = host.add(socket(4096));
        let host_skin = host.add(socket(4096));
        let relay = Relay::new(0, 796, host_console, host_loader, host_skin);
        let clients = [client.add(socket(4096)), client.add(socket(4096)), client.add(socket(4096))];
        let listeners = [guest.add(socket(4096)), guest.add(socket(4096)), guest.add(socket(4096))];
        for (h, port) in listeners.into_iter().zip([2323, 9701, 9702]) {
            guest.get_mut::<tcp::Socket>(h).listen(port).unwrap();
        }
        // No firmware here to ungate ETHER's own STBCR bit (rza1 mstp.rs,
        // 12 Dec 2026 module-standby enforcement, landed on main the same
        // day as this port): a board test that drives registers directly
        // calls `ungate_all`, the same as ether_replay.rs.
        let mut board = Board::new(&[], 0, &[]);
        board.soc.ungate_all();
        let mut s = Self { host_nic, client_nic, guest_nic, host_iface, client_iface, guest_iface,
            host, client, guest, clients, listeners, relay,
            board, mem: Ram::new(BASE, 1 << 20), cable: Cable::new(),
            rx: 0, tx: 0, time: 0, sent: [false; 3], banners: [0; 3] };
        // OHS's small-ring mode: four TX/eight RX descriptors, no linked
        // next words, 1536-byte buffers, polling rather than ETHER interrupts.
        for k in 0..8 {
            s.put(RX+16*k, 1 << 31 | if k == 7 { 1 << 30 } else { 0 });
            s.put(RX+16*k+4, 1536 << 16);
            s.put(RX+16*k+8, RX_DATA+1536*k);
        }
        for (o, v) in [(0x000, 3), (0x400, 3), (0x400, 0x40),
            (0x010, TX), (0x014, TX), (0x018, TX+48), (0x01c, 1),
            (0x030, RX), (0x034, RX), (0x038, RX+112), (0x03c, 1),
            (0x430, 0), (0x438, 0x80), (0x450, 0x70f), (0x458, 1),
            (0x460, 0), (0x4e4, 0), (0x508, 1518),
            (0x5c0, 0x0212_3456), (0x5c8, 0x789a), (0x500, 0x62), (0x410, 1)] { s.reg(o, v); }
        s
    }
    fn put(&mut self, at: u32, v: u32) { self.mem.write(at, &v.to_le_bytes()).unwrap(); }
    fn word(&mut self, at: u32) -> u32 {
        let mut b = [0; 4]; self.mem.read(at, &mut b).unwrap(); u32::from_le_bytes(b)
    }
    fn reg(&mut self, o: u32, v: u32) {
        self.board.write(&Ctx::default(), map::ETHER_BASE+o, 4, v, &mut self.mem).unwrap();
    }
    fn tick(&mut self) {
        self.time += 1;
        let now = Instant::from_millis(self.time);
        self.client_iface.poll(now, &mut self.client_nic, &mut self.client);
        self.host_iface.poll(now, &mut self.host_nic, &mut self.host);
        self.relay.step(self.time as u64 * 1000, &mut self.host);
        timer::service(&mut self.cable, &mut self.board, &mut self.mem);
        // The synthetic guest CPU drains only descriptors returned by DMA,
        // with the same WHOLE/error/length predicates as the OHS ring.
        for _ in 0..8 {
            let at = RX+16*self.rx;
            let status = self.word(at);
            if status & (1 << 31) != 0 { break; }
            assert_eq!(status & 0x3000_0000, 0x3000_0000);
            assert_eq!(status & 0x0a1f_0000, 0);
            let n = self.word(at+4) as u16 as usize;
            assert!((14..=1514).contains(&n));
            let mut frame = vec![0; n];
            self.mem.read(RX_DATA+1536*self.rx, &mut frame).unwrap();
            self.guest_nic.rx.borrow_mut().push_back(frame);
            self.put(at+4, 1536 << 16);
            self.put(at, 1 << 31 | if self.rx == 7 { 1 << 30 } else { 0 });
            self.rx = (self.rx+1)%8;
        }
        // Polling OHS restarts RR after returning descriptor ownership.
        if self.board.soc.dev.ether.read(&Ctx::default(), 0x410, 4) == 0 { self.reg(0x410, 1); }
        self.guest_iface.poll(now, &mut self.guest_nic, &mut self.guest);
        for (k, port) in [2323, 9701, 9702].into_iter().enumerate() {
            let s = self.guest.get_mut::<tcp::Socket>(self.listeners[k]);
            if s.state() == tcp::State::Closed {
                s.listen(port).unwrap(); self.sent[k] = false;
            }
            if s.state() == tcp::State::Established && !self.sent[k] {
                // Console and skin each require their own token first, the
                // same way OHS's own listeners do; the loader (k=1) is
                // banner-only, unchanged from before the skin pair existed.
                if k == 0 || k == 2 {
                    let expect = if k == 0 { TOKEN } else { SKIN_TOKEN };
                    if s.recv_queue() < expect.len() { continue; }
                    let mut b = [0; 128];
                    let n = s.recv_slice(&mut b).unwrap();
                    assert_eq!(&b[..n], expect);
                }
                assert_eq!(s.send_slice(BANNERS[k]).unwrap(), BANNERS[k].len());
                self.sent[k] = true; self.banners[k] += 1;
            }
            if s.state() == tcp::State::CloseWait { s.close(); }
        }
        loop {
            let frame = self.guest_nic.tx.borrow_mut().pop_front();
            let Some(frame) = frame else { break; };
            let at = TX+16*self.tx;
            assert_eq!(self.word(at) & (1 << 31), 0);
            self.mem.write(TX_DATA+1536*self.tx, &frame).unwrap();
            self.put(at+4, (frame.len() as u32) << 16);
            self.put(at+8, TX_DATA+1536*self.tx);
            self.put(at, 0xb000_0000 | if self.tx == 3 { 1 << 30 } else { 0 });
            self.reg(0x408, 3);
            assert_eq!(self.word(at) & (1 << 31), 0, "guest TX completion");
            self.tx = (self.tx+1)%4;
        }
    }
    fn probe(&mut self, k: usize, attempt: u16) {
        self.client.get_mut::<tcp::Socket>(self.clients[k]).abort();
        self.client.get_mut::<tcp::Socket>(self.clients[k]).connect(
            self.client_iface.context(), (Ipv4Address::new(10, 0, 0, 1), [2323, 17301, 17302][k]),
            41000+2*attempt+k as u16).unwrap();
        let mut token_sent = false; let mut received = Vec::new();
        for _ in 0..2000 {
            self.tick();
            let s = self.client.get_mut::<tcp::Socket>(self.clients[k]);
            if (k == 0 || k == 2) && s.can_send() && !token_sent {
                let token = if k == 0 { TOKEN } else { SKIN_TOKEN };
                assert_eq!(s.send_slice(token).unwrap(), token.len()); token_sent = true;
            }
            if s.can_recv() {
                let mut b = [0; 128]; let n = s.recv_slice(&mut b).unwrap(); received.extend_from_slice(&b[..n]);
            }
            if received == BANNERS[k] { break; }
        }
        assert_eq!(received, BANNERS[k], "port {} attempt={attempt} client={:?} guest={:?} banners={:?} tx={} fed-ok={} fed-fail={} rx={} entry={:?}",
            [2323, 17301, 17302][k], self.client.get_mut::<tcp::Socket>(self.clients[k]).state(),
            self.guest.get_mut::<tcp::Socket>(self.listeners[k]).state(), self.banners,
            relay::RAW_TX_FRAMES.load(Ordering::Relaxed), relay::RAW_FED_OK.load(Ordering::Relaxed),
            relay::RAW_FED_FAIL.load(Ordering::Relaxed), relay::RAW_RX_FRAMES.load(Ordering::Relaxed),
            self.board.lan_rx_feed_debug());
        // The real client's FIN must propagate through Side::step without
        // waiting for the relay's 30-second timeout; then reconnect promptly.
        self.client.get_mut::<tcp::Socket>(self.clients[k]).close();
        for _ in 0..100 { self.tick(); }
        assert_eq!(self.guest.get_mut::<tcp::Socket>(self.listeners[k]).state(), tcp::State::Listen);
    }
}
#[test]
fn connect_banner_fin_and_reconnect_cross_the_real_relay_and_guest_dma() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        links::ADDRESS.store(u32::from_be_bytes([10, 0, 0, 1]), Ordering::Release);
        let mut s = Loopback::new();
        for attempt in 0..2 { for k in 0..3 { s.probe(k, attempt); } }
        assert_eq!(s.banners, [2, 2, 2]);
        assert!(relay::RAW_FED_OK.load(Ordering::Relaxed) > 8, "exercise descriptor wrap");
        assert_eq!(relay::RAW_FED_FAIL.load(Ordering::Relaxed), 0);
        assert!(relay::TCP_SEEN.load(Ordering::Relaxed) > 0);
    }).unwrap().join().unwrap();
}
