use super::*;
use descriptors::*;
use std::{collections::VecDeque, vec, vec::Vec};

const ID: Identity = Identity {
    vid: 0xffff,
    pid: 1,
    manufacturer: "test fixture",
    product: "RX fixture",
    serial: "fixture-1",
};
#[derive(Default)]
struct FakeHost {
    events: VecDeque<(Event, Vec<u8>)>,
    packets: Vec<(u8, Vec<u8>)>,
    profile: Profile,
    busy: [bool; 6],
    halted: [bool; 32],
    address: u8,
    configured: bool,
    alt: [bool; 2],
    armed: [bool; 6],
    resets: usize,
}
impl FakeHost {
    fn send(&mut self, e: Event) {
        self.events.push_back((e, vec![]));
    }
    fn out(&mut self, ep: u8, b: &[u8]) {
        self.events
            .push_back((Event::Out { ep, len: b.len() }, b.to_vec()));
    }
    fn setup_packet(&mut self, kind: u8, request: u8, value: u16, index: u16, length: u16) {
        self.send(Event::Setup(Setup {
            kind,
            request,
            value,
            index,
            length,
        }));
    }
    fn take(&mut self, ep: u8) -> Option<Vec<u8>> {
        let at = self.packets.iter().position(|p| p.0 == ep)?;
        Some(self.packets.remove(at).1)
    }
}
impl Controller for FakeHost {
    fn profile(&self) -> Profile {
        self.profile
    }
    fn event(&mut self, b: &mut [u8; 128]) -> Event {
        let Some((e, data)) = self.events.pop_front() else {
            return Event::Idle;
        };
        b[..data.len()].copy_from_slice(&data);
        if let Event::InComplete(ep) = e {
            self.busy[ep as usize] = false;
        }
        e
    }
    fn reset(&mut self) {
        self.busy = [false; 6];
        self.halted = [false; 32];
        self.address = 0;
        self.configured = false;
        self.alt = [false; 2];
        self.packets.clear();
        self.resets += 1;
    }
    fn address(&mut self, a: u8) {
        self.address = a;
    }
    fn configure(&mut self, on: bool) {
        self.configured = on;
        self.busy[1..].fill(false);
        self.alt = [false; 2];
    }
    fn audio_alt(&mut self, input: bool, on: bool) {
        self.alt[input as usize] = on;
        if input {
            self.busy[3] = false;
        }
    }
    fn ready(&self, ep: u8) -> bool {
        !self.busy[ep as usize] && !self.halted[ep as usize + 16]
    }
    fn write_in(&mut self, ep: u8, b: &[u8]) -> bool {
        if !self.ready(ep) {
            return false;
        }
        self.packets.push((ep, b.to_vec()));
        self.busy[ep as usize] = true;
        true
    }
    fn arm_out(&mut self, ep: u8) {
        self.armed[ep as usize] = true;
    }
    fn halt(&mut self, ep: u8, on: bool) {
        self.halted[(ep & 15) as usize + if ep & 0x80 != 0 { 16 } else { 0 }] = on;
    }
    fn setup(&mut self) {
        self.busy[0] = false;
        self.halted[0] = false;
        self.halted[16] = false;
    }
}
fn dev(b: &Bridge) -> Device<'_, FakeHost> {
    Device::new(FakeHost::default(), b, ID, 0x98).unwrap()
}
fn setup(d: &mut Device<'_, FakeHost>, k: u8, r: u8, v: u16, i: u16, n: u16) {
    d.controller.setup_packet(k, r, v, i, n);
    d.poll();
}
fn ack(d: &mut Device<'_, FakeHost>, ep: u8) {
    d.controller.send(Event::InComplete(ep));
    d.poll();
}
fn set(d: &mut Device<'_, FakeHost>, k: u8, r: u8, v: u16, i: u16) {
    setup(d, k, r, v, i, 0);
    assert_eq!(d.controller.take(0), Some(vec![]));
    ack(d, 0);
}
fn enumerate(d: &mut Device<'_, FakeHost>) {
    d.controller.send(Event::Reset);
    d.poll();
    setup(d, 0x80, 6, 0x100, 0, 8);
    assert_eq!(d.controller.take(0).unwrap(), ID.device()[..8]);
    ack(d, 0);
    d.controller.out(0, &[]);
    d.poll();
    setup(d, 0, 5, 42, 0, 0);
    assert_eq!(d.controller.address, 0);
    d.controller.take(0);
    ack(d, 0);
    assert_eq!(d.controller.address, 42);
    let dd = read(d, 0x100, 0, 18);
    assert_eq!(dd, ID.device());
    let cfg = read(d, 0x200, 0, 512);
    assert_eq!(cfg.len(), CONFIG.len());
    set(d, 0, 9, 1, 0);
    assert!(d.configured());
}
fn read(d: &mut Device<'_, FakeHost>, v: u16, i: u16, n: u16) -> Vec<u8> {
    setup(d, 0x80, 6, v, i, n);
    let mut all = vec![];
    while let Some(p) = d.controller.take(0) {
        all.extend(p);
        ack(d, 0);
    }
    d.controller.out(0, &[]);
    d.poll();
    all
}

#[test]
fn fake_host_enumerates_and_walks_every_interface_endpoint_and_audio_graph() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    let cfg = read(&mut d, 0x200, 0, 512);
    assert_eq!(u16::from_le_bytes([cfg[2], cfg[3]]) as usize, cfg.len());
    assert_eq!(cfg[4], 5);
    assert_eq!(cfg[7], 0xc0);
    let mut at = 0;
    let mut endpoints = vec![];
    let mut ifaces = vec![];
    let mut ac = 0;
    while at < cfg.len() {
        let n = cfg[at] as usize;
        assert!(n >= 2 && at + n <= cfg.len());
        let desc = &cfg[at..at + n];
        match desc[1] {
            4 => ifaces.push((desc[2], desc[3], desc[4])),
            5 => endpoints.push(desc[2]),
            0x24 if desc[2] == 1 && n == 10 => {
                ac = u16::from_le_bytes([desc[5], desc[6]]) as usize;
            }
            _ => {}
        }
        at += n;
    }
    assert_eq!(at, cfg.len());
    assert_eq!(ac, 52);
    assert_eq!(
        endpoints,
        [EP_NOTIFY, EP_CIV_OUT, EP_CIV_IN, EP_AUDIO_IN, EP_AUDIO_OUT]
    );
    assert_eq!(
        ifaces,
        [
            (0, 0, 1),
            (1, 0, 2),
            (2, 0, 0),
            (3, 0, 0),
            (3, 1, 1),
            (4, 0, 0),
            (4, 1, 1)
        ]
    );
    assert_eq!(
        read(&mut d, 0x303, 0x409, 255)[2..],
        "fixture-1"
            .encode_utf16()
            .flat_map(u16::to_le_bytes)
            .collect::<Vec<_>>()
    );
}
#[test]
fn new_setup_aborts_pending_address_and_clears_a_stall() {
    let b = Bridge::new();
    let mut d = dev(&b);
    setup(&mut d, 0, 5, 21, 0, 0);
    d.controller.take(0);
    setup(&mut d, 0x80, 6, 0x100, 0, 18);
    d.controller.take(0);
    ack(&mut d, 0);
    assert_eq!(d.controller.address, 0);
    setup(&mut d, 0x80, 6, 0x600, 0, 10);
    assert!(d.controller.halted[16]);
    assert_eq!(read(&mut d, 0x100, 0, 18), ID.device());
    assert!(!d.controller.halted[16]);
}
#[test]
fn serial_stream_filters_keying_and_preserves_split_and_coalesced_safe_frames() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    let f = [0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd];
    d.controller.out(1, &f[..3]);
    d.poll();
    assert_eq!(b.to_guest.len(), 0);
    d.controller.out(1, &f[3..]);
    d.poll();
    d.controller
        .out(1, &[0xfe, 0xfe, 0x98, 0xe0, 0x1c, 0, 1, 0xfd]); // TX on
    d.controller
        .out(1, &[0xfe, 0xfe, 0x98, 0xe0, 0x17, 0x41, 0xfd]); // CW
    d.controller
        .out(1, &[0xfe, 0xfe, 0x98, 0xe0, 0x1a, 5, 0, 1, 1, 0xfd]); // opaque setting write
    d.controller.out(1, &f.repeat(2));
    d.poll();
    let mut buf = [0; 64];
    let n = b.to_guest.pop(&mut buf);
    assert_eq!(&buf[..n], f.repeat(3));
    b.from_guest.push(&[0xfe, 0xfe, 0xe0, 0x98, 3, 0xfd]);
    d.poll();
    assert_eq!(
        d.controller.take(1),
        Some(vec![0xfe, 0xfe, 0xe0, 0x98, 3, 0xfd])
    );
}
#[test]
fn no_transmit_opcode_can_bypass_the_frame_allowlist() {
    for op in 0..=255 {
        if matches!(op, 3 | 4 | 7 | 0x0f | 0x11) {
            continue;
        }
        assert!(!safe_civ(&[0xfe, 0xfe, 0x98, 0xe0, op, 0xfd], 0x98));
    }
    let b = Bridge::new();
    let mut parser = RxCiv::new();
    parser.feed(&[0xfe; 128], 0x98, &b.to_guest);
    parser.feed(&[0xfd], 0x98, &b.to_guest);
    parser.feed(&[0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd], 0x98, &b.to_guest);
    assert_eq!(b.to_guest.len(), 6);
    assert!(!safe_civ(
        &[0xfe, 0xfe, 0x98, 0xe0, 5, 0, 0, 0, 0xff, 0, 0xfd],
        0x98
    ));
}
#[test]
fn dtr_rts_break_and_tx_audio_have_no_guest_effect() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    for bits in 0..4 {
        set(&mut d, 0x21, 0x22, bits, 0);
    }
    set(&mut d, 0x21, 0x23, 0xffff, 0);
    setup(&mut d, 0x21, 0x20, 0, 0, 7);
    d.controller.out(0, &[0x80, 0x25, 0, 0, 0, 0, 8]);
    d.poll();
    d.controller.take(0);
    ack(&mut d, 0);
    setup(&mut d, 0xa1, 0x21, 0, 0, 7);
    assert_eq!(d.controller.take(0).unwrap(), [0x80, 0x25, 0, 0, 0, 0, 8]);
    ack(&mut d, 0);
    d.controller.out(0, &[]);
    d.poll();
    set(&mut d, 1, 11, 1, 4);
    for _ in 0..8 {
        d.controller.out(3, &[0x7f; 96]);
    }
    d.poll();
    assert_eq!(d.discarded_audio_bytes, 768);
    assert!(b.to_guest.is_empty());
    assert!(b.audio.is_empty());
}
#[test]
fn capture_is_exactly_one_little_endian_millisecond_and_underflow_is_silence() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    assert_eq!(b.push(&[55; 48]), 48);
    assert!(b.audio.is_empty());
    set(&mut d, 1, 11, 1, 3);
    b.push(&[-32768, 32767, 0x1234]);
    d.controller.send(Event::Sof(2047));
    d.poll();
    let packet = d.controller.take(3).unwrap();
    assert_eq!(packet.len(), 96);
    assert_eq!(&packet[..6], &[0, 0x80, 0xff, 0x7f, 0x34, 0x12]);
    assert!(packet[6..].iter().all(|x| *x == 0));
    ack(&mut d, 3);
    d.controller.send(Event::Sof(0));
    d.poll();
    assert_eq!(d.controller.take(3), Some(vec![0; 96]));
    set(&mut d, 1, 11, 0, 3);
    b.push(&[1; 48]);
    assert!(b.audio.is_empty());
}
#[test]
fn busy_capture_drops_time_and_suspend_resume_and_reset_drop_old_samples() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    set(&mut d, 1, 11, 1, 3);
    b.push(&[1; 48]);
    d.controller.send(Event::Sof(1));
    d.poll();
    d.controller.take(3);
    b.push(&[2; 48]);
    d.controller.send(Event::Sof(2));
    d.poll();
    assert_eq!(d.missed_audio_frames, 1);
    assert!(b.audio.is_empty());
    ack(&mut d, 3);
    b.push(&[3; 48]);
    d.controller.send(Event::Suspend);
    d.poll();
    assert!(b.audio.is_empty());
    b.push(&[4; 48]);
    assert!(b.audio.is_empty());
    d.controller.send(Event::Resume);
    d.poll();
    b.push(&[5; 48]);
    d.controller.send(Event::Sof(3));
    d.poll();
    assert_eq!(d.controller.take(3).unwrap(), [5, 0].repeat(48));
    d.controller.send(Event::Reset);
    d.poll();
    assert!(!b.active());
    assert!(!d.configured());
    assert!(!d.controller.alt[1]);
    assert!(b.audio.is_empty());
}
#[test]
fn session_change_discards_partial_ingress_and_does_not_replay_serial_output() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    let mut seen = 0;
    assert!(b.change(&mut seen));
    d.controller.out(1, &[0xfe, 0xfe, 0x98]);
    d.poll();
    b.from_guest.push(&[7; 64]);
    d.controller.send(Event::Reset);
    d.poll();
    set(&mut d, 0, 9, 1, 0);
    assert!(b.change(&mut seen));
    assert!(b.from_guest.is_empty());
    d.controller.out(1, &[0xe0, 3, 0xfd]);
    d.poll();
    assert!(b.to_guest.is_empty());
}
#[test]
fn stalled_bulk_endpoint_recovers_and_exact_packet_ends_with_zlp() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    set(&mut d, 2, 3, 0, 0x81);
    b.from_guest.push(&[0xaa; 64]);
    d.poll();
    assert!(d.controller.take(1).is_none());
    set(&mut d, 2, 1, 0, 0x81);
    assert_eq!(d.controller.take(1), Some(vec![0xaa; 64]));
    ack(&mut d, 1);
    assert_eq!(d.controller.take(1), Some(vec![]));
}
#[test]
fn malformed_requests_stall_instead_of_changing_streams_or_connection() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    for s in [
        (1, 11, 2, 3, 0),
        (1, 11, 1, 0x103, 0),
        (0x21, 0x22, 3, 0x100, 0),
        (0, 9, 2, 0, 0),
        (0, 5, 128, 0, 0),
        (0x22, 1, 0, 0x83, 3),
    ] {
        setup(&mut d, s.0, s.1, s.2, s.3, s.4);
        assert!(d.controller.halted[16]);
        assert_eq!(d.controller.alt, [false; 2]);
    }
}

#[test]
fn invalid_identity_never_constructs_a_device() {
    let b = Bridge::new();
    assert!(Device::new(FakeHost::default(), &b, Identity { vid: 0, ..ID }, 0x98).is_err());
    assert!(
        Device::new(
            FakeHost::default(),
            &b,
            Identity { product: "", ..ID },
            0x98
        )
        .is_err()
    );
}
#[test]
fn ingress_backpressure_keeps_whole_frames_and_new_session_skips_old_bytes() {
    let b = Bridge::new();
    let mut d = dev(&b);
    enumerate(&mut d);
    let mut seen = 0;
    b.change(&mut seen);
    let f = [0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd];
    while b.to_guest.free() >= 6 {
        d.controller.out(1, &f);
        d.poll();
    }
    assert!(b.to_guest.len().is_multiple_of(6));
    let before = b.to_guest.len();
    d.controller.out(1, &f);
    d.poll();
    assert_eq!(b.to_guest.len(), before);
    d.controller.send(Event::Reset);
    d.poll();
    set(&mut d, 0, 9, 1, 0);
    assert!(b.change(&mut seen));
    assert!(b.to_guest.is_empty());
    d.controller.out(1, &f);
    d.poll();
    assert_eq!(b.to_guest.len(), 6);
}
#[path = "dwc2_tests.rs"]
mod hardware;

#[test]
fn ic9700_enumerates_stereo_capture_two_serial_ports_and_refuses_playback_and_keying() {
    let bridge = Bridge::new();
    let host = FakeHost {
        profile: Profile::Ic9700,
        ..FakeHost::default()
    };
    let mut d = Device::new(host, &bridge, ID, 0xa2).unwrap();
    let cfg = read(&mut d, 0x200, 0, 512);
    assert_eq!(u16::from_le_bytes([cfg[2], cfg[3]]) as usize, cfg.len());
    assert_eq!(cfg[4], 6);
    let mut at = 0;
    let mut endpoints = vec![];
    let mut alts = vec![];
    while at < cfg.len() {
        let desc = &cfg[at..at + cfg[at] as usize];
        match desc[1] {
            4 => alts.push((desc[2], desc[3])),
            5 => {
                endpoints.push(desc[2]);
                if desc[2] == EP_AUDIO_IN {
                    assert_eq!((desc[3], desc[4], desc[5]), (5, 196, 0));
                }
            }
            0x24 if desc.len() == 11 && desc[2] == 2 => {
                assert_eq!(&desc[4..], &[2, 2, 16, 1, 0x80, 0xbb, 0]);
            }
            _ => {}
        }
        at += desc.len();
    }
    assert_eq!(endpoints, [0x82, 1, 0x81, 0x85, 4, 0x84, 0x83]);
    assert_eq!(
        alts.iter()
            .filter(|x| x.1 == 1)
            .copied()
            .collect::<Vec<_>>(),
        [(3, 1)]
    );
    set(&mut d, 0, 9, 1, 0);
    set(&mut d, 1, 11, 1, 3);
    use hv_core::pcm::PcmSink;
    let samples: Vec<i16> = (0..48).flat_map(|i| [i * 123, -i * 217]).collect();
    bridge.push(&samples);
    d.controller.send(Event::Sof(1));
    d.poll();
    assert_eq!(
        d.controller.take(3).unwrap(),
        samples[..94]
            .iter()
            .flat_map(|v| v.to_le_bytes())
            .collect::<Vec<_>>()
    );
    // Interface 4 belongs to CDC B: it has no playback alternate setting.
    setup(&mut d, 1, 11, 1, 4, 0);
    assert!(d.controller.halted[16]);
    for interface in [0, 4] {
        set(&mut d, 0x21, 0x22, 3, interface); // DTR + RTS inert
        set(&mut d, 0x21, 0x23, 0xffff, interface); // break inert
        setup(&mut d, 0x21, 0x20, 0, interface, 7);
        d.controller.out(0, &[0x80, 0x25, 0, 0, 0, 0, 8]);
        d.poll();
        d.controller.take(0);
        ack(&mut d, 0);
    }
    d.controller
        .out(4, &[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd]);
    d.controller
        .out(1, &[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd]);
    d.controller.out(3, &[0x7f; 96]);
    d.poll();
    assert_eq!(d.discarded_data_bytes, 8);
    assert_eq!(d.discarded_audio_bytes, 0);
    assert!(bridge.to_guest.is_empty());
    d.controller.out(1, &[0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd]);
    d.poll();
    let mut serial = [0; 8];
    assert_eq!(bridge.to_guest.pop(&mut serial), 6);
    assert_eq!(&serial[..6], &[0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd]);
    d.controller.send(Event::InComplete(3));
    d.controller.send(Event::Sof(2));
    d.poll();
    let mut tail: Vec<_> = samples[94..].iter().flat_map(|s| s.to_le_bytes()).collect();
    tail.resize(192, 0);
    assert_eq!(d.controller.take(3), Some(tail));
    bridge.push(&samples);
    d.controller.send(Event::Reset);
    d.poll();
    assert!(bridge.audio.is_empty());
    assert!(!bridge.active());
}

#[test]
fn ic9700_async_capture_corrects_clock_fill_in_whole_stereo_frames() {
    use hv_core::pcm::PcmSink;
    let bridge = Bridge::new();
    let host = FakeHost {
        profile: Profile::Ic9700,
        ..FakeHost::default()
    };
    let mut d = Device::new(host, &bridge, ID, 0xa2).unwrap();
    set(&mut d, 0, 9, 1, 0);
    set(&mut d, 1, 11, 1, 3);
    let samples: Vec<i16> = (0..96).flat_map(|n| [n, -n]).collect();
    bridge.push(&samples[..144]); // 72 frames: high water sends 49
    d.controller.send(Event::Sof(1));
    d.poll();
    let packet = d.controller.take(3).unwrap();
    assert_eq!(packet.len(), 196);
    assert_eq!(
        packet,
        samples[..98]
            .iter()
            .flat_map(|s| s.to_le_bytes())
            .collect::<Vec<_>>()
    );
    bridge.push(&samples[144..]); // now 47 frames: short packet preserves L/R
    ack(&mut d, 3);
    d.controller.send(Event::Sof(2));
    d.poll();
    let packet = d.controller.take(3).unwrap();
    assert_eq!(packet.len(), 188);
    assert_eq!(
        packet,
        samples[98..]
            .iter()
            .flat_map(|s| s.to_le_bytes())
            .collect::<Vec<_>>()
    );
    assert!(bridge.audio.is_empty());
}

#[test]
fn ic9700_sustained_clock_drift_and_producer_jitter_preserve_every_stereo_frame() {
    use hv_core::pcm::PcmSink;
    // Nonzero, distinct channels identify gaps, repeats and channel swaps,
    // including across the PCM ring and SOF counter wraps. No wall clock.
    let stereo = |frame: u64| {
        let left = (frame % 30_000 + 1) as i16;
        [left, -left]
    };
    for ppm in [-500, -100, 0, 100, 500] {
        let bridge = Bridge::new();
        let host = FakeHost {
            profile: Profile::Ic9700,
            ..FakeHost::default()
        };
        let mut d = Device::new(host, &bridge, ID, 0xa2).unwrap();
        set(&mut d, 0, 9, 1, 0);
        set(&mut d, 1, 11, 1, 3);
        let (mut generated, mut received) = (0u64, 0u64);
        let (mut short, mut long) = (0, 0);
        for ms in 1..=120_000i64 {
            // Start steady, then introduce +/-125 us of producer scheduling
            // variation. The source clock remains independent of USB SOF.
            let jitter = if ms < 1000 {
                0
            } else {
                [0, 4, -4, 6, -6, 3, -3][ms as usize % 7]
            };
            let target = (ms * 48_000 * (1_000_000 + ppm) / 1_000_000_000 + jitter) as u64;
            let samples: Vec<_> = (generated..target).flat_map(stereo).collect();
            assert_eq!(bridge.push(&samples), samples.len(), "{ppm} ppm, ms {ms}");
            generated = target;
            d.controller.send(Event::InComplete(3));
            d.controller.send(Event::Sof((ms & 0x7ff) as u16));
            d.poll();
            let packet = d.controller.take(3).unwrap();
            assert!(matches!(packet.len(), 188 | 192 | 196));
            short += usize::from(packet.len() == 188);
            long += usize::from(packet.len() == 196);
            for frame in packet.chunks_exact(4) {
                let actual = [
                    i16::from_le_bytes([frame[0], frame[1]]),
                    i16::from_le_bytes([frame[2], frame[3]]),
                ];
                assert_eq!(actual, stereo(received), "{ppm} ppm, ms {ms}, frame {received}");
                received += 1;
            }
            assert_eq!(generated - received, bridge.audio.len() as u64 / 2);
            assert!(bridge.audio.len() <= 96, "bounded queued stereo frames");
        }
        assert_eq!((bridge.audio.dropped(), d.missed_audio_frames), (0, 0));
        if ppm < 0 {
            assert!(short > long);
        }
        if ppm > 0 {
            assert!(long > short);
        }
    }
}

#[test]
fn ic7300_enumerates_one_civ_port_and_stereo_capture_playback_with_playback_discarded() {
    let bridge = Bridge::new();
    let host = FakeHost {
        profile: Profile::Ic7300,
        ..FakeHost::default()
    };
    let mut d = Device::new(host, &bridge, ID, 0x94).unwrap();
    let cfg = read(&mut d, 0x200, 0, 512);
    assert_eq!(u16::from_le_bytes([cfg[2], cfg[3]]) as usize, cfg.len());
    assert_eq!(cfg[4], 5); // one ACM pair + 3 UAC1 interfaces, as on the 7610
    let mut at = 0;
    let mut endpoints = vec![];
    let mut ifaces = vec![];
    let mut ac = 0;
    let mut channels = vec![];
    while at < cfg.len() {
        let n = cfg[at] as usize;
        assert!(n >= 2 && at + n <= cfg.len());
        let desc = &cfg[at..at + n];
        match desc[1] {
            4 => ifaces.push((desc[2], desc[3], desc[4])),
            5 => {
                endpoints.push(desc[2]);
                if matches!(desc[2], EP_AUDIO_IN | EP_AUDIO_OUT) {
                    // Synchronous, 48 stereo frames/ms fixed: see
                    // Profile::audio_bytes's doc comment for why this
                    // differs from the 9700's asynchronous 196.
                    assert_eq!((desc[3], desc[4], desc[5]), (0x0d, 192, 0));
                }
            }
            0x24 if desc[2] == 1 && n == 10 => {
                ac = u16::from_le_bytes([desc[5], desc[6]]) as usize;
            }
            // Input terminal (len 12) and format type (len 11) share
            // subtype 2 in different descriptor contexts; length tells
            // them apart. bNrChannels sits at a different offset in each.
            0x24 if desc[2] == 2 && n == 12 => channels.push(desc[7]),
            0x24 if desc[2] == 2 && n == 11 => channels.push(desc[5]),
            _ => {}
        }
        at += n;
    }
    assert_eq!(at, cfg.len());
    assert_eq!(ac, 52);
    assert_eq!(
        endpoints,
        [EP_NOTIFY, EP_CIV_OUT, EP_CIV_IN, EP_AUDIO_IN, EP_AUDIO_OUT]
    );
    assert_eq!(
        ifaces,
        [
            (0, 0, 1),
            (1, 0, 2),
            (2, 0, 0),
            (3, 0, 0),
            (3, 1, 1),
            (4, 0, 0),
            (4, 1, 1)
        ]
    );
    // Every channel field in the AC/AS graph is 2: the PCM2901E's two
    // ADC/DAC channels (interfaces-audio.md 822-AUD-02/15), not the
    // 7610's mono microphone/speaker pair.
    assert_eq!(channels, [2, 2, 2, 2]);
    set(&mut d, 0, 9, 1, 0);
    assert!(d.configured());

    // CI-V still rides the single ACM port, at the 7300's own address.
    d.controller.out(1, &[0xfe, 0xfe, 0x94, 0xe0, 3, 0xfd]);
    d.poll();
    let mut buf = [0; 16];
    let n = bridge.to_guest.pop(&mut buf);
    assert_eq!(&buf[..n], &[0xfe, 0xfe, 0x94, 0xe0, 3, 0xfd]);

    // USB playback enumerates (the PCM2901E really is bidirectional, and
    // IC1003 can select USB modulation into the TX chain) but, exactly as
    // on the 7610, hv has no route from a guest-bound USB playback byte
    // into audio or keying: it is discarded, never reaching the bridge.
    set(&mut d, 1, 11, 1, 4);
    // The fake event buffer is capped at 128 bytes; split each 192-byte
    // stereo millisecond into two OUT packets, as a real host's driver
    // would be free to do for an isochronous transfer of this size.
    for _ in 0..8 {
        d.controller.out(3, &[0x7f; 96]);
    }
    d.poll();
    assert_eq!(d.discarded_audio_bytes, 768);
    assert!(bridge.to_guest.is_empty());
    assert!(bridge.audio.is_empty());

    // Capture is one stereo millisecond at a time: fixed 48 frames/ms,
    // not the 9700's variable/async scheme.
    use hv_core::pcm::PcmSink;
    set(&mut d, 1, 11, 1, 3);
    bridge.push(&[-32768, 32767, 0x1234, -1]);
    d.controller.send(Event::Sof(1));
    d.poll();
    let packet = d.controller.take(3).unwrap();
    assert_eq!(packet.len(), 192);
    assert_eq!(&packet[..8], &[0, 0x80, 0xff, 0x7f, 0x34, 0x12, 0xff, 0xff]);
    assert!(packet[8..].iter().all(|x| *x == 0));
}
