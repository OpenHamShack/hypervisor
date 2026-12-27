//! ETHER as the RZ/A1H hardware manual (R01UH0403EJ, section 26) has it,
//! where an easier model would let a driver pass that silicon fails: the
//! E-DMAC's start register, TR's two bits, the receive filter and CAM, the
//! receive status a multicast frame carries, the intelligent checksum that
//! is on at reset, and PAUSE frames. Every set-up goes through MMIO.
#![cfg(feature = "ether-wire")]
use hv_core::mmio::{Ctx, Device, GuestMem, Io, testkit::{Irqs, Ram}};
use rza1::ether::Ether;
#[cfg(not(feature = "snapshot"))]
use rza1::ether::RxResult;

const BASE: u32 = 0x2080_0000;
const TX: u32 = BASE;
const RX: u32 = BASE + 0x100;
const TXBUF: u32 = BASE + 0x1000;
const RXBUF: u32 = BASE + 0x4000;
const CAP: u32 = 1536;
const N: u32 = 4;

const EDSR: u32 = 0x000;
const TDLAR: u32 = 0x010;
const TDFAR: u32 = 0x014;
const RDLAR: u32 = 0x030;
const RDFAR: u32 = 0x034;
const EDMR: u32 = 0x400;
const EDTRR: u32 = 0x408;
const EDRRR: u32 = 0x410;
const EESR: u32 = 0x428;
const TRSCER: u32 = 0x438;
const RMFCR: u32 = 0x440;
const RMCR: u32 = 0x458;
const CSMR: u32 = 0x4e4;
const ECMR: u32 = 0x500;
const PFRCR: u32 = 0x560;
const MAHR: u32 = 0x5c0;
const MALR: u32 = 0x5c8;
const MAFCR: u32 = 0x778;
const ARSTR: u32 = 0x1800;
const TSU_FWSLC: u32 = 0x1838;
const TSU_TEN: u32 = 0x1864;
const TSU_POST3: u32 = 0x1878;
const TSU_ADRH0: u32 = 0x1900;

const ACT: u32 = 1 << 31;
const DLE: u32 = 1 << 30;
const WHOLE: u32 = 3 << 28;
const RFE: u32 = 1 << 27;
const RCSE: u32 = 1 << 26;
const RMAF: u32 = 1 << 23;
const ECMR_PRM: u32 = 1;
const ECMR_DM: u32 = 2;
const ECMR_TE_RE: u32 = 3 << 5;
const ECMR_MCT: u32 = 1 << 13;
const ECMR_RXF: u32 = 1 << 17;
const ECMR_PFR: u32 = 1 << 18;
const ECMR_RCSC: u32 = 1 << 23;
const ECMR_TRCCM: u32 = 1 << 26;

const OURS: [u8; 6] = [0x02, 0x12, 0x34, 0x56, 0x78, 0x9a];
const OTHER: [u8; 6] = [0x02, 0x12, 0x34, 0x56, 0x78, 0x9b];
const MDNS: [u8; 6] = [0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb];
const BCAST: [u8; 6] = [0xff; 6];

struct Rig {
    e: Ether,
    mem: Ram,
    irq: Irqs,
    now: u64,
}

impl Rig {
    fn new() -> Rig {
        Rig { e: Ether::new(359), mem: Ram::new(BASE, 1 << 16), irq: Irqs::default(), now: 0 }
    }
    fn ctx(&self) -> Ctx { Ctx { now_ns: self.now } }
    fn w(&mut self, o: u32, v: u32) {
        let c = self.ctx();
        self.e.write(&c, o, 4, v);
        self.e.update(&c, &mut Io { mem: &mut self.mem, irq: &mut self.irq });
    }
    fn tick(&mut self, ns: u64) {
        self.now += ns;
        let c = self.ctx();
        self.e.update(&c, &mut Io { mem: &mut self.mem, irq: &mut self.irq });
    }
    fn r(&mut self, o: u32) -> u32 { self.e.read(&Ctx::default(), o, 4) }
    fn put(&mut self, at: u32, v: u32) { self.mem.write(at, &v.to_le_bytes()).unwrap(); }
    fn word(&mut self, at: u32) -> u32 {
        let mut b = [0; 4];
        self.mem.read(at, &mut b).unwrap();
        u32::from_le_bytes(b)
    }
    /// ohs9700's ether_rx_ring_init/ether_tx_ring_init: N each, ACT on the
    /// receive side, DLE on the last.
    fn lay_rings(&mut self) {
        for k in 0..N {
            let dle = if k == N - 1 { DLE } else { 0 };
            self.put(RX + 16 * k, ACT | dle);
            self.put(RX + 16 * k + 4, CAP << 16);
            self.put(RX + 16 * k + 8, RXBUF + CAP * k);
            self.put(TX + 16 * k, dle);
            self.put(TX + 16 * k + 8, TXBUF + CAP * k);
        }
    }
    fn mac(&mut self) {
        self.w(MAHR, u32::from_be_bytes(OURS[..4].try_into().unwrap()));
        self.w(MALR, u16::from_be_bytes([OURS[4], OURS[5]]) as u32);
    }
    /// A driver that does what the manual asks: EDSR, all four list
    /// registers, continuous reception, CSMR left at its reset value.
    fn up(&mut self, ecmr: u32) {
        self.w(ECMR, 0);
        self.w(EDMR, 3);
        self.w(EDSR, 3);
        self.mac();
        self.lay_rings();
        for (o, v) in [(TDLAR, TX), (TDFAR, TX), (RDLAR, RX), (RDFAR, RX), (EDMR, 0x40), (RMCR, 1)] {
            self.w(o, v);
        }
        self.w(ECMR, ecmr | ECMR_TE_RE);
        self.w(EDRRR, 1);
    }
    fn feed(&mut self, f: &[u8]) -> bool {
        self.e.receive_frame(f, &mut Io { mem: &mut self.mem, irq: &mut self.irq })
    }
    /// Queue one frame in transmit descriptor `k` as ohs9700's ether_tx_send.
    fn queue(&mut self, k: u32, f: &[u8]) {
        self.mem.write(TXBUF + CAP * k, f).unwrap();
        let dle = if k == N - 1 { DLE } else { 0 };
        self.put(TX + 16 * k + 4, (f.len() as u32) << 16);
        self.put(TX + 16 * k, ACT | WHOLE | dle);
    }
    fn sent(&mut self) -> Option<Vec<u8>> {
        let mut out = [0; 1600];
        self.e.tx_take(&mut out).map(|n| out[..n].to_vec())
    }
}

fn frame(dest: [u8; 6], ethertype: u16, body: &[u8]) -> Vec<u8> {
    let mut f = dest.to_vec();
    f.extend_from_slice(&[0x02, 0, 0, 0, 0, 1]);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f.extend_from_slice(body);
    f
}

/// An IPv4/UDP datagram with a correct UDP checksum.
fn udp(dest: [u8; 6], payload: &[u8]) -> Vec<u8> {
    let (src, dst) = ([10u8, 0, 2, 2], [10u8, 0, 2, 15]);
    let len = 8 + payload.len();
    let mut ip = vec![0x45, 0, 0, 0, 0, 1, 0, 0, 64, 17, 0, 0];
    ip[2..4].copy_from_slice(&((20 + len) as u16).to_be_bytes());
    ip.extend_from_slice(&src);
    ip.extend_from_slice(&dst);
    let mut u = vec![0, 67, 0, 68, 0, 0, 0, 0];
    u[4..6].copy_from_slice(&(len as u16).to_be_bytes());
    u.extend_from_slice(payload);
    let sum = |d: &[u8], mut a: u32| {
        for c in d.chunks(2) { a += u16::from_be_bytes([c[0], *c.get(1).unwrap_or(&0)]) as u32; }
        while a > 0xffff { a = (a & 0xffff) + (a >> 16); }
        a
    };
    let ipsum = !(sum(&ip, 0) as u16);
    ip[10..12].copy_from_slice(&ipsum.to_be_bytes());
    let mut pseudo = src.to_vec();
    pseudo.extend_from_slice(&dst);
    pseudo.extend_from_slice(&[0, 17]);
    pseudo.extend_from_slice(&(len as u16).to_be_bytes());
    let usum = !(sum(&u, sum(&pseudo, 0)) as u16);
    u[6..8].copy_from_slice(&usum.to_be_bytes());
    ip.extend_from_slice(&u);
    frame(dest, 0x0800, &ip)
}

/// ohs9700's net/network_interface.c ether_bring_up and
/// xNetworkInterfaceOutput as of 3a353df, register for register: it never
/// writes EDSR, TDLAR/TDFAR or RDLAR/RDFAR, leaves RMCR at 0, and kicks
/// transmission with EDTRR = 1. On silicon that moves no frame either
/// way; this model must not be kinder.
#[test]
fn ohs9700_bring_up_as_written_moves_no_frames() {
    let mut r = Rig::new();
    let ecmr = r.r(ECMR);
    r.w(ECMR, ecmr & !ECMR_TE_RE);
    r.w(EDMR, 3);
    assert_eq!(r.r(EDMR) & 3, 0);
    r.mac();
    r.lay_rings();
    r.w(EDMR, 0x40);
    r.w(ECMR, ECMR_DM | ECMR_TE_RE);
    r.w(EDRRR, 1);
    assert_eq!((r.r(TDLAR), r.r(RDLAR), r.r(RDFAR)), (0, 0, 0), "the rings were never registered");
    let dhcp = udp(BCAST, b"discover");
    r.queue(0, &dhcp);
    r.w(EDTRR, 1);
    assert_eq!(r.r(EDTRR), 0, "TR = 01 is a halt; the E-DMAC clears it");
    assert_eq!(r.sent(), None, "nothing goes out on TR = 01");
    assert_eq!(r.word(TX) & ACT, ACT, "the descriptor stays the E-DMAC's for ever");
    assert!(!r.feed(&udp(OURS, b"offer")));
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.e.last_rx.result, RxResult::UnitStopped);
    assert_eq!(r.word(RX) & ACT, ACT, "no frame reaches ohs9700's ring");
    assert_eq!(r.r(RMFCR), 1, "counted missed");

    // EDSR alone is not enough: the E-DMAC now walks from address 0.
    r.w(EDSR, 3);
    r.w(EDTRR, 3);
    assert_eq!(r.sent(), None);
    assert_eq!(r.word(TX) & ACT, ACT);
}

/// The same driver with the four things it lacks: transmit and continuous
/// receive then work through a wrap of both rings.
#[test]
fn the_manuals_bring_up_moves_frames_both_ways() {
    let mut r = Rig::new();
    r.up(ECMR_DM);
    for i in 0..N + 2 {
        let k = i % N;
        let f = udp(BCAST, &[i as u8; 20]);
        r.queue(k, &f);
        r.w(EDTRR, 3);
        assert_eq!(r.sent().as_deref(), Some(&f[..]));
        assert_eq!(r.word(TX + 16 * k) & ACT, 0);
        let g = udp(OURS, &[i as u8; 30]);
        assert!(r.feed(&g), "frame {i}");
        assert_eq!(r.word(RX + 16 * k) & (ACT | WHOLE), WHOLE);
        assert_eq!(r.word(RX + 16 * k + 4) & 0xffff, g.len().max(60) as u32);
        assert_eq!(r.r(EDRRR), 1, "RMCR.RNC keeps RR set");
        r.put(RX + 16 * k, ACT | if k == N - 1 { DLE } else { 0 });
    }
}

#[test]
fn only_tr_11_transmits() {
    let mut r = Rig::new();
    r.up(0);
    let f = udp(BCAST, b"x");
    r.queue(0, &f);
    for tr in [1, 2, 0] {
        r.w(EDTRR, tr);
        assert_eq!((r.r(EDTRR), r.sent()), (0, None), "TR = {tr:02b}");
    }
    r.w(EDTRR, 3);
    assert_eq!(r.sent().as_deref(), Some(&f[..]));
}

/// EDSR starts the units; EDMR's software reset keeps it (stock writes it
/// once, before SWRT|SWRR); ARSTR clears it.
#[test]
fn edsr_starts_the_units_and_survives_only_the_software_reset() {
    let mut r = Rig::new();
    r.up(0);
    r.w(EDMR, 3);
    for (o, v) in [(TDLAR, TX), (TDFAR, TX), (RDLAR, RX), (RDFAR, RX), (EDMR, 0x40), (RMCR, 1), (ECMR, ECMR_TE_RE), (EDRRR, 1)] {
        r.w(o, v);
    }
    r.mac();
    assert!(r.feed(&udp(OURS, b"a")), "EDSR kept through SWRT|SWRR");
    r.w(ARSTR, 1);
    for (o, v) in [(TDLAR, TX), (TDFAR, TX), (RDLAR, RX), (RDFAR, RX), (EDMR, 0x40), (RMCR, 1), (ECMR, ECMR_TE_RE), (EDRRR, 1)] {
        r.w(o, v);
    }
    r.mac();
    r.lay_rings();
    assert!(!r.feed(&udp(OURS, b"b")), "ARSTR stopped both units");
    assert_eq!(r.r(EDRRR), 1, "RR waits for ENR");
    let f = udp(BCAST, b"c");
    r.queue(0, &f);
    r.w(EDTRR, 3);
    assert_eq!(r.sent(), None);
    r.w(EDSR, 3);
    assert_eq!(r.sent().as_deref(), Some(&f[..]), "the waiting request starts with ENT");
    assert!(r.feed(&udp(OURS, b"d")));
}

#[test]
fn unicast_broadcast_and_promiscuous_filtering() {
    let mut r = Rig::new();
    r.up(0);
    assert!(r.feed(&udp(OURS, b"u")));
    assert!(r.feed(&udp(BCAST, b"b")));
    assert!(!r.feed(&udp(OTHER, b"o")));
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.e.last_rx.result, RxResult::AddressFilter);
    assert_eq!(r.r(EESR) & (1 << 18 | 1 << 17), 1 << 18, "a filtered frame sets nothing");
    assert_eq!(r.r(RMFCR), 0, "nor is it missed");
    r.up(ECMR_PRM);
    assert!(r.feed(&udp(OTHER, b"o")));
    assert_eq!(r.word(RX) & (RFE | RMAF), 0);
}

/// Multicast: all, with the CAM unused; MCT = 0 refuses CAM entries,
/// MCT = 1 takes only them; entries 16-31 count only through POSTENL.
#[test]
fn multicast_follows_the_cam_and_mct() {
    let other = [0x01, 0x00, 0x5e, 0x00, 0x00, 0x01];
    let h = u32::from_be_bytes(MDNS[..4].try_into().unwrap());
    let l = u16::from_be_bytes([MDNS[4], MDNS[5]]) as u32;
    let mut r = Rig::new();
    r.up(0);
    assert!(r.feed(&udp(MDNS, b"m")) && r.feed(&udp(other, b"m")), "no CAM entries: all multicast");
    // Entry 3, enabled: referred to without POSTENU.
    r.w(TSU_ADRH0 + 24, h);
    r.w(TSU_ADRH0 + 28, l);
    r.w(TSU_TEN, 1 << 28);
    r.up(0);
    assert!(!r.feed(&udp(MDNS, b"m")), "MCT = 0 refuses what the CAM holds");
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.e.last_rx.result, RxResult::MulticastFilter);
    assert!(r.feed(&udp(other, b"m")));
    r.up(ECMR_MCT);
    assert!(r.feed(&udp(MDNS, b"m")));
    assert!(!r.feed(&udp(other, b"m")), "MCT = 1 takes only CAM entries");
    assert!(r.feed(&udp(BCAST, b"b")), "broadcast is not subject to the CAM");
    // The same address in entry 20 instead: ignored until POSTENL + POST20.
    r.w(TSU_TEN, 1 << 11);
    r.w(TSU_ADRH0 + 160, h);
    r.w(TSU_ADRH0 + 164, l);
    r.up(ECMR_MCT);
    assert!(r.feed(&udp(other, b"m")), "entry 20 not referred to: CAM unused");
    r.w(TSU_FWSLC, 1 << 12);
    r.w(TSU_POST3, 1 << (31 - 16));
    r.up(ECMR_MCT);
    assert!(r.feed(&udp(MDNS, b"m")));
    assert!(!r.feed(&udp(other, b"m")));
}

/// A multicast frame is written back with RFS7 (RMAF) and, unless
/// TRSCER.RMAFCE masks it, RFE - so a driver that drops on RFE alone loses
/// mDNS. EESR.RMAF and MAFCR follow; MAFCR clears per ECMR.TRCCM.
#[test]
fn multicast_frames_carry_rmaf_and_count() {
    let mut r = Rig::new();
    r.up(0);
    r.w(CSMR, 0);
    assert!(r.feed(&udp(MDNS, b"m")));
    assert_eq!(r.word(RX), WHOLE | RFE | RMAF);
    assert_eq!(r.r(EESR) & (1 << 7), 1 << 7);
    assert!(r.feed(&udp(BCAST, b"b")));
    assert_eq!(r.word(RX + 16), WHOLE, "broadcast: no RMAF (an assumption)");
    assert_eq!(r.r(MAFCR), 1);
    r.w(MAFCR, 0);
    assert_eq!(r.r(MAFCR), 0, "TRCCM = 0: cleared by a write");
    r.w(ECMR, 0);
    r.w(EDMR, 3);
    r.w(EDSR, 3);
    for (o, v) in [(TDLAR, TX), (TDFAR, TX), (RDLAR, RX), (RDFAR, RX), (EDMR, 0x40), (RMCR, 1), (CSMR, 0), (TRSCER, 0x80)] {
        r.w(o, v);
    }
    r.mac();
    r.lay_rings();
    r.w(ECMR, ECMR_TRCCM | ECMR_TE_RE);
    r.w(EDRRR, 1);
    assert!(r.feed(&udp(MDNS, b"m")));
    assert_eq!(r.word(RX), WHOLE | RMAF, "RMAFCE: RFS7 still written, RFE not");
    assert_eq!(r.r(MAFCR), 1);
    assert_eq!(r.r(MAFCR), 0, "TRCCM = 1: cleared by the read");
}

/// CSMR resets to CSEBL|CSMD: unless a driver writes it 0, every received
/// frame's RD0 low half carries the intelligent checksum (table 26.3).
#[test]
fn the_intelligent_checksum_is_on_at_reset() {
    let mut r = Rig::new();
    r.up(0);
    assert_eq!(r.r(CSMR), 0xc000_001a);
    let good = udp(OURS, b"checksum me");
    assert!(r.feed(&good));
    assert_eq!(r.word(RX), WHOLE | 0xffff, "good UDP: RCS = ffff, RCSE = 0");
    let mut bad = good.clone();
    let n = bad.len();
    bad[n - 1] ^= 0x40;
    assert!(r.feed(&bad), "a bad checksum is still delivered");
    assert_eq!(r.word(RX + 16) & (RCSE | RFE), RCSE);
    let arp = frame(BCAST, 0x0806, &[0; 28]);
    assert!(r.feed(&arp));
    assert_eq!(r.word(RX + 32), WHOLE, "not IP: RCS = 0, RCSE = 0");
    r.w(CSMR, 0);
    r.up(0);
    r.w(CSMR, 0);
    assert!(r.feed(&good));
    assert_eq!(r.word(RX), WHOLE);
}

/// ECMR.RCSC: the data field's sum is appended in place of the CRC and
/// counted in RDL.
#[test]
fn rcsc_appends_the_sum_to_the_frame() {
    let mut r = Rig::new();
    r.up(ECMR_RCSC);
    let f = udp(OURS, &[0x11; 40]);
    assert!(r.feed(&f));
    assert_eq!(r.word(RX + 4) & 0xffff, f.len() as u32 + 2);
    let mut got = vec![0; f.len() + 2];
    r.mem.read(RXBUF, &mut got).unwrap();
    assert_eq!(&got[..f.len()], &f[..]);
    let mut a: u32 = 0;
    for c in f[14..].chunks(2) { a += u16::from_be_bytes([c[0], *c.get(1).unwrap_or(&0)]) as u32; }
    while a > 0xffff { a = (a & 0xffff) + (a >> 16); }
    assert_eq!(&got[f.len()..], &(a as u16).to_be_bytes());
}

/// PAUSE: with RXF = 0 just a multicast frame; with RXF it is counted,
/// holds transmission for TIME quanta, and reaches memory only with PFR.
#[test]
fn pause_frames_hold_transmission_only_with_rxf() {
    let pause = frame([0x01, 0x80, 0xc2, 0, 0, 1], 0x8808, &[0, 1, 0x01, 0x00]); // 256 quanta
    let mut r = Rig::new();
    r.up(0);
    r.w(CSMR, 0);
    assert!(r.feed(&pause), "RXF = 0: an ordinary multicast frame");
    assert_eq!(r.word(RX), WHOLE | RFE | RMAF);
    assert_eq!(r.r(PFRCR), 0);

    r.up(ECMR_RXF);
    assert!(!r.feed(&pause));
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.e.last_rx.result, RxResult::PauseConsumed);
    assert_eq!(r.r(PFRCR), 1);
    assert_eq!(r.word(RX) & ACT, ACT, "consumed by the E-MAC");
    let f = udp(BCAST, b"held");
    r.queue(0, &f);
    r.w(EDTRR, 3);
    assert_eq!(r.sent(), None, "256 x 512 bit times at 100 Mbit/s: 1.31 ms");
    r.tick(1_000_000);
    assert_eq!(r.sent(), None);
    r.tick(400_000);
    assert_eq!(r.sent().as_deref(), Some(&f[..]));

    r.up(ECMR_RXF | ECMR_PFR);
    assert!(r.feed(&pause), "PFR: passed on to the E-DMAC as well");
    assert_eq!(r.r(PFRCR), 1);
}
