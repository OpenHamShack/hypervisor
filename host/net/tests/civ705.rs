//! Real TCP over in-memory Ethernet, production socket pools, rings and mux.
//! Radio byte timing is controlled here so broadcasts can split a pending turn.
use bcm2710_net::{civ705::{ClientLink, Mux, Port, Services, CLIENTS, FRAME}, links::CIV_PORT};
use input::{civ::{ME, TURN_MS}, deck::{IC705, Lit}};
use smoltcp::{
    iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::tcp, time::Instant,
    wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

#[path = "../../../hv/src/netlink/stream705.rs"]
mod bridge;

type Queue = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Wire { rx: Queue, tx: Queue }
struct Rx(Vec<u8>);
struct Tx(Queue);
impl RxToken for Rx { fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R { f(&self.0) } }
impl TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut p = vec![0; len]; let r = f(&mut p); self.0.borrow_mut().push_back(p); r
    }
}
impl Device for Wire {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        self.rx.borrow_mut().pop_front().map(|p| (Rx(p), Tx(self.tx.clone())))
    }
    fn transmit(&mut self, _: Instant) -> Option<Tx> { Some(Tx(self.tx.clone())) }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default(); c.medium = Medium::Ethernet; c.max_transmission_unit = 1514; c
    }
}
fn buffer() -> &'static mut [u8] { Box::leak(vec![0; 4096].into_boxed_slice()) }
struct End { wire: Wire, iface: Interface, sockets: SocketSet<'static> }
impl End {
    fn new(mut wire: Wire, id: u8) -> Self {
        let mut c = Config::new(HardwareAddress::Ethernet(EthernetAddress([2, 0, 0, 0, 0, id])));
        c.random_seed = id as u64;
        let mut iface = Interface::new(c, &mut wire, Instant::ZERO);
        iface.update_ip_addrs(|a| { a.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24)).unwrap(); });
        let storage = Box::leak(Box::new([const { SocketStorage::EMPTY }; 8]));
        Self { wire, iface, sockets: SocketSet::new(&mut storage[..]) }
    }
    fn poll(&mut self, now: u64) {
        self.iface.poll(Instant::from_millis(now as i64), &mut self.wire, &mut self.sockets);
    }
}
#[derive(Default)]
struct Radio { rx: VecDeque<u8>, sent: Vec<Vec<u8>> }
impl Port for Radio {
    fn civ_room(&self) -> usize { FRAME }
    fn civ_feed(&mut self, b: &[u8]) -> usize {
        assert!(self.rx.is_empty(), "no command while radio output is still queued");
        if !b.is_empty() { self.sent.push(b.to_vec()); } b.len()
    }
    fn civ_take(&mut self) -> Option<u8> { self.rx.pop_front() }
}
impl bridge::Port for Radio {
    fn civ_room(&self) -> usize { Port::civ_room(self) }
    fn civ_feed(&mut self, b: &[u8]) -> usize { Port::civ_feed(self, b) }
    fn civ_take(&mut self) -> Option<u8> { Port::civ_take(self) }
}
struct Rig {
    server: End, client: End, pool: Services, handles: [SocketHandle; 2],
    links: Box<[ClientLink; CLIENTS]>, mux: Mux, radio: Radio, now: u64,
    deck: bool, states: Vec<(usize, Option<Lit>)>, allowed: bool,
}
impl Rig {
    fn new(deck: bool) -> Self {
        Self::at(deck, 0)
    }
    fn at(deck: bool, base: usize) -> Self {
        let a: Queue = Default::default(); let b: Queue = Default::default();
        let mut server = End::new(Wire { rx: a.clone(), tx: b.clone() }, 1);
        let mut client = End::new(Wire { rx: b, tx: a }, 2);
        let pool = Services::new(&mut server.sockets, base, core::array::from_fn(|_| (buffer(), buffer())));
        let handles = core::array::from_fn(|i| {
            let mut s = tcp::Socket::new(tcp::SocketBuffer::new(buffer()), tcp::SocketBuffer::new(buffer()));
            s.set_nagle_enabled(false);
            s.connect(client.iface.context(), (Ipv4Address::new(10, 0, 0, 1), CIV_PORT), 10000 + i as u16).unwrap();
            client.sockets.add(s)
        });
        let mut r = Self { server, client, pool, handles, links: Box::new(core::array::from_fn(|_| ClientLink::new())),
            mux: Mux::new(), radio: Radio::default(), now: 0, deck: false, states: vec![], allowed: true };
        r.ticks(10);
        assert!(r.links[base].is_connected() && r.links[base + 1].is_connected(), "two clients on the same listening port");
        r.deck = deck;
        r
    }
    fn socket(&mut self, i: usize) -> &mut tcp::Socket<'static> { self.client.sockets.get_mut(self.handles[i]) }
    fn tick(&mut self) {
        self.pool.step_links_allowed(&mut self.server.sockets, &self.links, self.allowed);
        self.server.poll(self.now); self.client.poll(self.now);
        self.pool.step_links_allowed(&mut self.server.sockets, &self.links, self.allowed);
        self.service(); self.now += 1;
    }
    fn service(&mut self) {
        self.mux.service(&mut self.radio, &self.links, self.now, self.deck.then_some(&IC705), 1,
            &mut |k, v| self.states.push((k, v)));
    }
    fn ticks(&mut self, n: usize) { for _ in 0..n { self.tick(); } }
    fn say(&mut self, f: &[u8]) { self.radio.rx.extend(f); self.tick(); }
    fn read(&mut self, i: usize) -> Vec<u8> {
        self.ticks(3);
        let mut out = vec![];
        while self.socket(i).can_recv() {
            self.socket(i).recv(|b| { out.extend_from_slice(b); (b.len(), ()) }).unwrap();
        }
        out
    }
}
const QUERY: [u8; 6] = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
const ANSWER: [u8; 11] = [0xfe, 0xfe, 0xe0, 0xa4, 3, 0, 0, 0x10, 0x14, 0, 0xfd];
const FREQ: [u8; 11] = [0xfe, 0xfe, 0, 0xa4, 0, 0, 0x40, 0x07, 0x07, 0, 0xfd];
const MODE: [u8; 8] = [0xfe, 0xfe, 0, 0xa4, 1, 1, 2, 0xfd];

#[test]
fn broadcasts_during_a_request_reach_both_tcp_clients_and_leave_the_answer_private() {
    for deck in [false, true] {
        let mut r = Rig::new(deck);
        r.socket(0).send_slice(&QUERY).unwrap();
        // Keep the deck from polling until TCP has delivered the first request.
        r.deck = false; r.ticks(3); r.deck = deck;
        assert_eq!(r.radio.sent, [QUERY]);
        r.socket(1).send_slice(&QUERY).unwrap(); // Both use the usual E0 address.
        r.say(&FREQ[..5]);
        assert_eq!(r.radio.sent.len(), 1, "partial unsolicited frame holds the line");
        r.say(&FREQ[5..]); r.say(&MODE);
        r.say(&QUERY); // USB echo is not an answer either.
        assert_eq!(r.radio.sent.len(), 1, "broadcast and echo cannot release the turn");
        let mut other = ANSWER; other[3] = 0xa2;
        r.say(&other);
        assert_eq!(r.radio.sent.len(), 1, "another radio cannot release the turn");
        r.say(&ANSWER);
        assert_eq!(r.radio.sent, [QUERY, QUERY], "only the real answer releases client two");
        // The other radio's frame to E0 is no one's answer, so it passes to
        // the session that has spoken as E0 (client two has not, yet).
        let mut expected = FREQ.to_vec(); expected.extend(MODE); expected.extend(QUERY); expected.extend(other); expected.extend(ANSWER);
        assert_eq!(r.read(0), expected);
        let mut broadcast = FREQ.to_vec(); broadcast.extend(MODE);
        assert_eq!(r.read(1), broadcast);
        r.say(&ANSWER);
        assert_eq!(r.read(1), ANSWER);
        assert!(r.read(0).is_empty(), "identical controller addresses still have private replies");
        if deck {
            let q = r.radio.sent.last().unwrap().clone();
            assert_eq!(q, [0xfe, 0xfe, 0xa4, ME, 0x16, 0x50, 0xfd]);
            let n = r.radio.sent.len();
            let unsolicited = [0xfe, 0xfe, 0, 0xa4, 0x16, 0x50, 1, 0xfd];
            r.say(&unsolicited);
            assert!(r.states.is_empty(), "a broadcast is observed without satisfying the deck's read");
            assert_eq!(r.radio.sent.len(), n);
            let reply = [0xfe, 0xfe, ME, 0xa4, 0x16, 0x50, 1, 0xfd];
            r.say(&reply);
            assert_eq!(r.states, [(5, Some(Lit::On))], "the pending deck read still matches");
            assert_eq!(r.read(0), unsolicited);
            assert_eq!(r.read(1), unsolicited, "the deck's private answer is never broadcast");
        }
    }
}

#[test]
fn a_slow_client_holds_usb_until_every_broadcast_can_be_delivered_whole() {
    let mut r = Rig::new(false);
    r.links[1].from_radio.push(&[0x55; 4096]);
    r.radio.rx.extend(FREQ);
    r.service();
    assert_eq!(r.radio.rx.len(), FREQ.len(), "USB is not drained while one recipient is full");
    assert!(r.links[0].from_radio.is_empty());
    r.links[1].from_radio.clear();
    r.service();
    assert_eq!(r.read(0), FREQ); assert_eq!(r.read(1), FREQ);
}

#[test]
fn a_reconnected_slot_does_not_inherit_an_old_request_or_reply() {
    let mut r = Rig::new(false);
    r.links[0].to_radio.push(&QUERY);
    r.service();
    r.links[0].disconnected(); r.links[0].connected();
    r.links[0].to_radio.push(&QUERY);
    r.radio.rx.extend(ANSWER);
    r.service();
    assert!(r.links[0].from_radio.is_empty(), "the old session's answer is dropped");
    assert_eq!(r.radio.sent.len(), 2, "the new request follows the old answer");
    r.radio.rx.extend(ANSWER); r.service();
    assert_eq!(r.read(0), ANSWER);
}

#[test]
fn incomplete_client_frames_stay_separate_and_an_unanswered_request_times_out() {
    let mut r = Rig::new(false);
    r.links[0].to_radio.push(&QUERY[..4]);
    r.links[1].to_radio.push(&QUERY);
    r.service();
    assert_eq!(r.radio.sent, [QUERY]);
    r.links[0].to_radio.push(&QUERY[4..]);
    r.service();
    assert_eq!(r.radio.sent.len(), 1);
    r.now += TURN_MS - 1; r.service();
    assert_eq!(r.radio.sent.len(), 1);
    r.now += 1; r.service();
    assert_eq!(r.radio.sent, [QUERY, QUERY], "only a bounded timeout permits a missing reply");
}

#[test]
fn all_interface_pools_share_broadcasts_without_sharing_answers() {
    for base in [0, 4, 8] {
        let mut r = Rig::at(false, base);
        let extra = (base + 4) % CLIENTS;
        r.links[extra].connected();
        r.links[extra].to_radio.push(&QUERY);
        r.service();
        r.say(&FREQ); r.say(&MODE); r.say(&ANSWER);
        let mut broadcasts = FREQ.to_vec(); broadcasts.extend(MODE);
        assert_eq!(r.read(0), broadcasts); assert_eq!(r.read(1), broadcasts);
        let mut out = [0; 64];
        let n = r.links[extra].from_radio.pop(&mut out);
        broadcasts.extend(ANSWER);
        assert_eq!(&out[..n], broadcasts, "the other interface owns the answer");
    }
}

#[test]
fn a_client_using_the_decks_controller_address_still_gets_its_own_answer() {
    let mut r = Rig::new(false);
    let q = [0xfe, 0xfe, 0xa4, ME, 0x16, 0x50, 0xfd];
    r.links[0].to_radio.push(&q); r.service(); r.deck = true;
    let wrong_sub = [0xfe, 0xfe, ME, 0xa4, 0x16, 0x22, 1, 0xfd];
    r.say(&wrong_sub);
    assert_eq!(r.radio.sent.len(), 1, "a different subcommand is not an answer");
    let reply = [0xfe, 0xfe, ME, 0xa4, 0x16, 0x50, 1, 0xfd];
    r.say(&reply);
    // The wrong subcommand is still addressed to the client's controller:
    // it passes through, without finishing the turn.
    let mut both = wrong_sub.to_vec(); both.extend(reply);
    assert_eq!(r.read(0), both);
    assert!(r.read(1).is_empty() && r.states.is_empty());
    assert_eq!(r.radio.sent.len(), 2, "the deck now owns its own read");
    r.say(&reply);
    assert_eq!(r.states, [(5, Some(Lit::On))]);
    assert!(r.read(0).is_empty());
}

#[test]
fn the_actual_timer_bridge_restarts_without_losing_tcp_sessions() {
    use bcm2710_net::civ705::LINKS;
    struct OldClient;
    impl bridge::Client for OldClient {
        fn read(&self, _: &mut [u8]) -> usize { panic!("the old single-client link must be unused") }
        fn room(&self) -> usize { panic!("the old single-client link must be unused") }
        fn write(&self, _: &[u8]) -> usize { panic!("the old single-client link must be unused") }
    }
    LINKS[0].connected(); LINKS[1].connected();
    let mut radio = Radio::default();
    let mut s = bridge::Stream::new(None);
    let run = |s: &mut bridge::Stream, radio: &mut Radio, t: u64| {
        assert!(s.due(t));
        assert!(!s.due(t + 999_999), "the existing millisecond service limit");
        s.service(radio, &OldClient, t, 0, &mut [], &mut |_, _| panic!("no deck"));
    };
    LINKS[0].to_radio.push(&QUERY);
    run(&mut s, &mut radio, 600_000_000_000);
    radio.rx.extend(&FREQ[..5]);
    run(&mut s, &mut radio, 600_001_000_000);
    assert_eq!(radio.sent, [QUERY]);
    s.restart();
    LINKS[1].to_radio.push(&QUERY);
    run(&mut s, &mut radio, 0);
    assert_eq!(radio.sent, [QUERY, QUERY], "old boot's partial frame and pending turn were forgotten");
    radio.rx.extend(FREQ); radio.rx.extend(ANSWER);
    run(&mut s, &mut radio, 1_000_000);
    let mut out = [0; 64];
    let n = LINKS[0].from_radio.pop(&mut out); assert_eq!(&out[..n], FREQ);
    let n = LINKS[1].from_radio.pop(&mut out);
    let mut expected = FREQ.to_vec(); expected.extend(ANSWER); assert_eq!(&out[..n], expected);
    LINKS[0].disconnected(); LINKS[1].disconnected();
}

#[test]
fn a_frame_to_a_controller_with_no_request_in_flight_reaches_the_sessions_that_spoke_as_it() {
    let mut r = Rig::new(false);
    // Client one speaks as E0 and is answered; client two speaks as E1.
    r.links[0].to_radio.push(&QUERY); r.service();
    r.say(&ANSWER);
    let mut q1 = QUERY; q1[3] = 0xe1;
    r.links[1].to_radio.push(&q1); r.service();
    let mut a1 = ANSWER; a1[2] = 0xe1;
    r.say(&a1);
    assert_eq!(r.read(0), ANSWER); assert_eq!(r.read(1), a1);
    // Nothing is pending now. A late or self-started frame to E0 is not
    // dropped, and does not reach the client that speaks as E1.
    let late = [0xfe, 0xfe, 0xe0, 0xa4, 0x27, 0, 1, 0xfd];
    r.say(&late);
    assert_eq!(r.read(0), late);
    assert!(r.read(1).is_empty());
    // A reconnected slot has not spoken yet, so it gets none either.
    r.links[0].disconnected(); r.links[0].connected();
    r.say(&late);
    assert!(r.links[0].from_radio.is_empty());
    assert_eq!(r.radio.sent.len(), 2, "no frame here started a turn");
}

#[test]
fn role_changes_revoke_every_civ_session_and_keep_radio_interfaces_closed() {
    use bcm2710_net::roles::{Layout, Policy};
    for policy in [
        Policy { layout: Layout::Single, radio_present: false, radio_wifi: false },
        Policy { layout: Layout::Split, radio_present: true, radio_wifi: false },
        Policy { layout: Layout::Split, radio_present: true, radio_wifi: true },
    ] {
        for interface in 0..3 {
            let base = interface * 4;
            let mut r = Rig::at(false, base);
            r.allowed = policy.role(interface).debug();
            r.links[base].to_radio.push(&QUERY);
            r.tick();
            assert_eq!(r.links[base].is_connected(), r.allowed);
            assert_eq!(r.links[base + 1].is_connected(), r.allowed);
            if !r.allowed {
                assert!(r.radio.sent.is_empty(), "revoked input never reaches the mux");
                for (_, s) in r.server.sockets.iter() {
                    if let smoltcp::socket::Socket::Tcp(s) = s { assert!(!s.is_open()); }
                }
                r.ticks(10);
                assert!(!r.socket(0).is_active() && !r.socket(1).is_active());
            }
        }
    }
}

#[test]
fn debug_fallback_reopens_civ_without_inheriting_a_revoked_session() {
    let mut r = Rig::at(false, 4);
    r.links[4].to_radio.push(&QUERY);
    r.allowed = false;
    r.ticks(10);
    r.links[4].from_radio.push(&ANSWER);
    r.allowed = true;
    let ctx = r.client.iface.context();
    r.client.sockets.get_mut::<tcp::Socket>(r.handles[0])
        .connect(ctx, (Ipv4Address::new(10, 0, 0, 1), CIV_PORT), 11000).unwrap();
    r.ticks(10);
    assert!(r.links[4].is_connected());
    assert!(r.radio.sent.is_empty());
    assert!(r.read(0).is_empty());
    r.socket(0).send_slice(&QUERY).unwrap();
    r.ticks(3); r.say(&ANSWER);
    assert_eq!(r.read(0), ANSWER);
}

#[test]
fn firmware_tuning_replies_drive_the_shared_chain_and_commands_do_not() {
    use parts::iq::{Chain, Mode};
    let mut r = Rig::new(false);
    r.links[0].to_radio.push(&QUERY); r.tick(); r.say(&ANSWER);
    assert_eq!(r.mux.tuning(), (Some(14_100_000), None));
    // A broadcast from this radio is authoritative, regardless of which
    // client's turn is pending. Outbound writes and echoes cannot retune.
    r.say(&MODE);
    let mut chain = Chain::<512>::new(12_000, 14_100_000);
    let tune = r.mux.tuning(); chain.tune(tune.0.unwrap() as i64, Mode::civ(tune.1.unwrap()));
    for n in 0..12_000 {
        let a = core::f64::consts::TAU * 1500.0 * n as f64 / 12_000.0;
        chain.push([(a.cos()*8000.0) as i32, (a.sin()*8000.0) as i32]);
    }
    let before = chain.level;
    let moved = [0xfe,0xfe,0,0xa4,0,0,0,0x20,0x14,0,0xfd];
    r.say(&moved);
    let tune = r.mux.tuning(); assert_eq!(tune.0,Some(14_200_000));
    chain.tune(tune.0.unwrap() as i64,Mode::civ(tune.1.unwrap()));
    for _ in 0..12_000 { assert_eq!(chain.push([8000,0]),Some(0)); }
    assert!(chain.level < before-300,"CI-V retune moves the channel outside the I/Q capture");
}

#[test]
fn a_frame_past_the_512_byte_cap_is_dropped_without_corrupting_the_next_one() {
    // A runaway or malformed USB stream (no 0xfd for the whole cap) must not
    // be delivered as if it were a real broadcast, and must not leave the
    // receiver's frame state stuck so the next real frame is lost too.
    let mut r = Rig::new(false);
    let mut garbage = vec![0xfe, 0xfe];
    garbage.extend(std::iter::repeat_n(0u8, FRAME)); // crosses the FRAME cap with no terminator
    garbage.push(0xfd); // first 0xfd the receiver sees once it starts dropping
    r.say(&garbage);
    assert!(r.read(0).is_empty(), "an over-cap frame is never delivered to a client");
    r.say(&FREQ); r.say(&MODE);
    let mut broadcasts = FREQ.to_vec(); broadcasts.extend(MODE);
    assert_eq!(r.read(0), broadcasts, "a normal broadcast right after an overrun still gets through");
}

#[test]
fn a_short_terminated_frame_from_the_radio_is_dropped_as_noise() {
    // Fewer than six bytes cannot hold a real CI-V frame (addresses plus
    // the FE FE preamble and the FD terminator); Frame::valid() rejects it,
    // and that must mean silently dropped, not broadcast or treated as an
    // answer to whatever request happens to be pending.
    let mut r = Rig::new(false);
    r.links[0].to_radio.push(&QUERY); r.service();
    r.say(&[0xfe, 0xfe, 0xfd]); // terminates at once; too short to be real
    assert_eq!(r.radio.sent.len(), 1, "noise does not finish the pending request's turn");
    assert!(r.read(0).is_empty(), "noise shorter than a real frame is never delivered");
    r.say(&ANSWER);
    assert_eq!(r.read(0), ANSWER, "the real answer still arrives right after");
}
