//! A fake LAN client and fake guest CPU exercise the real timer bridge,
//! Ethernet DMA, guest rings and Pi UDP dispatcher. No firmware or sockets.
#![cfg(feature = "ether9700")]
#[path = "../../../hv/src/netlink_ether9700.rs"]
mod timer;
use bcm2710_net::{
    guest_udp::{self, IFACES, Ports, SLOTS, SendError, Udp},
    links, roles,
};
use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
use ic9700::{
    board::Board,
    lan::{Cable, GUEST, PORTS},
};
use rza1::map;
use std::{collections::VecDeque, sync::atomic::Ordering};
const MAC: [u8; 6] = [2, 0, 0, 0, 0, 2];
const PEER: [u8; 4] = [203, 0, 113, 20];
const RX: u32 = 0x2000_1000;
const TX: u32 = 0x2000_1800;
const BUFFER: u32 = 0x2000_2000;
#[derive(Default)]
struct Peer {
    bound: Vec<u16>,
    waiting: VecDeque<(usize, Vec<u8>)>,
    received: Vec<(u16, u16, Vec<u8>)>,
}
impl Udp for Peer {
    fn has(&self, i: usize) -> bool {
        i == 0
    }
    fn bind(&mut self, _: usize, _: usize, port: u16) -> bool {
        self.bound.push(port);
        true
    }
    fn close(&mut self, _: usize, _: usize) {}
    fn send(
        &mut self,
        k: usize,
        _: usize,
        peer: [u8; 4],
        port: u16,
        b: &[u8],
    ) -> Result<(), SendError> {
        assert_eq!(peer, PEER);
        self.received.push((self.bound[k], port, b.to_vec()));
        Ok(())
    }
    fn recv(&mut self, k: usize, _: usize, b: &mut [u8]) -> Option<(usize, [u8; 4], u16)> {
        if self.waiting.front()?.0 != k {
            return None;
        }
        let (_, data) = self.waiting.pop_front()?;
        b[..data.len()].copy_from_slice(&data);
        Some((data.len(), PEER, 41001 + k as u16))
    }
}
impl bcm2710_net::guest_tcp::Tcp for Peer {}
impl bcm2710_net::guest_dns::Dns for Peer {}
fn rs(kind: u16, body: &[u8]) -> Vec<u8> {
    let mut b = vec![0; 16 + body.len()];
    let n = b.len() as u32;
    b[..4].copy_from_slice(&n.to_le_bytes());
    b[4..6].copy_from_slice(&kind.to_le_bytes());
    b[8..12].copy_from_slice(&0x12345678u32.to_le_bytes());
    b[12..16].copy_from_slice(&0x87654321u32.to_le_bytes());
    b[16..].copy_from_slice(body);
    b
}
fn ethernet(port: u16, payload: &[u8]) -> Vec<u8> {
    let n = 42 + payload.len();
    let mut b = vec![0; n.max(60)];
    b[..6].copy_from_slice(&[2, 0, 0, 0, 0, 1]);
    b[6..12].copy_from_slice(&MAC);
    b[12..15].copy_from_slice(&[8, 0, 0x45]);
    b[16..18].copy_from_slice(&((n - 14) as u16).to_be_bytes());
    b[22] = 64;
    b[23] = 17;
    b[26..30].copy_from_slice(&GUEST);
    b[30..34].copy_from_slice(&PEER);
    let mut sum = 0u32;
    for word in b[14..34].chunks_exact(2) {
        sum += u16::from_be_bytes([word[0], word[1]]) as u32;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    b[24..26].copy_from_slice(&(!(sum as u16)).to_be_bytes());
    b[34..36].copy_from_slice(&port.to_be_bytes());
    b[36..38].copy_from_slice(&(41001 + (port - 50001)).to_be_bytes());
    b[38..40].copy_from_slice(&((payload.len() + 8) as u16).to_be_bytes());
    b[42..n].copy_from_slice(payload);
    b
}
struct Rig {
    board: Board,
    mem: Ram,
    cable: Cable,
    cpu_rx: usize,
}
impl Rig {
    fn new() -> Self {
        let mut s = Self {
            board: Board::new(&[], 0, &[]),
            mem: Ram::new(0x2000_0000, 10 << 20),
            cable: Cable::new(),
            cpu_rx: 0,
        };
        for k in 0..16u32 {
            s.word(RX + 16 * k, 1 << 31 | if k == 15 { 1 << 30 } else { 0 });
            s.word(RX + 16 * k + 4, 1536 << 16);
            s.word(RX + 16 * k + 8, BUFFER + 1536 * k);
        }
        // EDSR first, as stock does: the E-DMAC's units start nowhere else.
        s.reg(0x000, 3);
        s.reg(0x030, RX);
        s.reg(0x034, RX);
        s.reg(0x010, TX);
        s.reg(0x014, TX);
        s.reg(0x400, 0x40);
        s.reg(0x500, 0x60);
        s.reg(0x458, 1);
        s.reg(0x5c0, 0x0200_0000);
        s.reg(0x5c8, 2);
        s.reg(0x430, 1 << 18);
        s.reg(0x410, 1);
        s
    }
    fn word(&mut self, at: u32, v: u32) {
        self.mem.write(at, &v.to_le_bytes()).unwrap();
    }
    fn reg(&mut self, o: u32, v: u32) {
        self.board
            .write(&Ctx::default(), map::ETHER_BASE + o, 4, v, &mut self.mem)
            .unwrap();
    }
    fn tick(&mut self) {
        timer::service(&mut self.cable, &mut self.board, &mut self.mem);
    }
    fn send(&mut self, port: u16, b: &[u8]) {
        let frame = ethernet(port, b);
        self.mem.write(0x2000_c000, &frame).unwrap();
        self.word(TX, 0xf400_0000);
        self.word(TX + 4, (frame.len() as u32) << 16);
        self.word(TX + 8, 0x2000_c000);
        self.reg(0x014, TX);
        self.reg(0x408, 3);
        self.tick();
    }
    fn receive(&mut self) -> Vec<u8> {
        let mut d = [0; 8];
        self.mem.read(RX + 16 * self.cpu_rx as u32, &mut d).unwrap();
        assert_eq!(
            u32::from_le_bytes(d[..4].try_into().unwrap()) & 0x8000_0000,
            0,
            "DMA delivered frame"
        );
        assert_eq!(
            u32::from_le_bytes(d[..4].try_into().unwrap()) & 0x3000_0000,
            0x3000_0000
        );
        let n = u32::from_le_bytes(d[4..8].try_into().unwrap()) as u16 as usize;
        let mut b = vec![0; n];
        self.mem
            .read(BUFFER + 1536 * self.cpu_rx as u32, &mut b)
            .unwrap();
        self.cpu_rx += 1;
        let ip_len = u16::from_be_bytes([b[16], b[17]]) as usize;
        assert_eq!(&b[..6], &MAC);
        assert_eq!(&b[30..34], &GUEST);
        b[42..14 + ip_len].to_vec()
    }
}
#[test]
fn fake_peer_reaches_native_dma_and_remote_tx_never_reaches_the_guest() {
    std::thread::Builder::new()
        .stack_size(32 << 20)
        .spawn(|| {
            assert!(IFACES >= 2);
            assert!(SLOTS >= 3);
            links::ADDRESS.store(u32::from_be_bytes([203, 0, 113, 2]), Ordering::Release);
            roles::RADIO_ADDR.store(u32::from_be_bytes([203, 0, 113, 2]), Ordering::Release);
            let mut r = Rig::new();
            let mut sockets = Ports::new();
            let mut peer = Peer::default();
            r.tick();
            sockets.step(&mut peer);
            assert_eq!(peer.bound, PORTS);
            // Fake guest's first frame learns its MAC; its control reply travels
            // byte-for-byte through TX descriptors, the timer, rings and UDP.
            let here = rs(4, &[]);
            r.send(50001, &here);
            sockets.step(&mut peer);
            assert_eq!(peer.received.pop().unwrap(), (50001, 41001, here));
            for k in 0..3 {
                let hello = rs(3, &[]);
                peer.waiting.push_back((k, hello.clone()));
                sockets.step(&mut peer);
                r.tick();
                assert_eq!(r.receive(), hello);
            }
            let mut cmd = vec![0xc1, 6, 0, 0, 1, 0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd];
            let read = rs(0, &cmd);
            peer.waiting.push_back((1, read.clone()));
            sockets.step(&mut peer);
            r.tick();
            assert_eq!(r.receive(), read);
            // A complete TX command still consumes its outer sequence in the
            // real firmware; the only command the CPU sees is unsupported FF.
            cmd = vec![0xc1, 8, 0, 0, 2, 0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd];
            peer.waiting.push_back((1, rs(0, &cmd)));
            sockets.step(&mut peer);
            r.tick();
            let refused = r.receive();
            assert_eq!(&refused[25..28], &[0xff; 3]);
            // The fake CPU returns NG. The bridge preserves the native reply.
            let ng = rs(0, &[0xc1, 6, 0, 0, 2, 0xfe, 0xfe, 0xe0, 0xa2, 0xfa, 0xfd]);
            r.send(50002, &ng);
            sockets.step(&mut peer);
            assert_eq!(peer.received.pop().unwrap(), (50002, 41002, ng));
            // Native receive PCM remains opaque, including its inner sequence.
            let pcm = rs(0, &[0x80, 0, 0, 17, 0, 0, 0, 4, 0x34, 0x12, 0x78, 0x56]);
            r.send(50003, &pcm);
            sockets.step(&mut peer);
            assert_eq!(peer.received.pop().unwrap(), (50003, 41003, pcm.clone()));
            // E1.50: capabilities 0xa8, conninfo 0x90; RX audio is
            // 16-byte transport + 8-byte audio header + <=1364 bytes.
            // Synthetic bytes check the actual DMA/timer/socket route at
            // every 48 kHz PCM16 mono/stereo fragment size. The bridge
            // must preserve opaque flags and both sequences, even on resend.
            // Sources: 201ffa34, 201ff34c, 201fe830..201fe8d0.
            for (port, size) in [
                (50001, 168),
                (50001, 144),
                (50003, 1388),
                (50003, 580),
                (50003, 1136),
            ] {
                let mut native = rs(0, &vec![0x39; size - 16]);
                native[6..8].copy_from_slice(&65535u16.to_le_bytes());
                if port == 50003 {
                    native[16] = 0x81;
                    native[18..20].copy_from_slice(&65535u16.to_be_bytes());
                    native[22..24].copy_from_slice(&((size - 24) as u16).to_be_bytes());
                }
                for _ in 0..2 {
                    r.send(port, &native);
                    sockets.step(&mut peer);
                    assert_eq!(
                        peer.received.pop().unwrap(),
                        (port, 41001 + (port - 50001), native.clone())
                    );
                }
            }
            let before = r.cpu_rx;
            peer.waiting.push_back((2, pcm));
            sockets.step(&mut peer);
            r.tick();
            let mut d = [0; 4];
            r.mem.read(RX + 16 * before as u32, &mut d).unwrap();
            assert_ne!(
                u32::from_le_bytes(d) & 1 << 31,
                0,
                "incoming modulation never DMA'd"
            );
            assert_eq!(r.cable.refused, 2);
            // Role/link loss drains packets without entering the guest.
            links::ADDRESS.store(0, Ordering::Release);
            roles::RADIO_ADDR.store(0, Ordering::Release);
            peer.waiting.push_back((0, rs(3, &[])));
            sockets.step(&mut peer);
            r.tick();
            assert!(!r.board.parts.phy.regs.link_up());
            assert_eq!(guest_udp::TO_GUEST.len(), 0);
        })
        .unwrap()
        .join()
        .unwrap();
}
