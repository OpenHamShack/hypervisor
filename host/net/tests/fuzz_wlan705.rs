#![cfg(feature = "guest-udp")]
//! Raw SPI plus production UDP rings. All addresses are documentation-only;
//! the socket implementation below cannot reach a network.
#[path = "../../../tests/support/fuzz.rs"]
mod fuzz;
use bcm2710_net::{
    guest_dns::Dns,
    guest_tcp::Tcp,
    guest_udp::{self as u, SendError, Udp},
};
use fuzz::{Fuzz, cases};
use hv_core::udpframe::{self as wire, Header};
use ic705::wlan::{self, Lan, Nwp};

#[derive(Default)]
struct Mock {
    full: bool,
    attempts: usize,
    refill: usize,
    flood: bool,
    receives: usize,
    incoming: Option<Vec<u8>>,
    bound: [[u16; u::IFACES]; u::SLOTS],
}
impl Tcp for Mock {}
impl Dns for Mock {}
impl Udp for Mock {
    fn has(&self, _: usize) -> bool {
        true
    }
    fn bind(&mut self, slot: usize, i: usize, port: u16) -> bool {
        self.bound[slot][i] = port;
        true
    }
    fn close(&mut self, slot: usize, i: usize) {
        self.bound[slot][i] = 0;
    }
    fn send(
        &mut self,
        slot: usize,
        i: usize,
        _: [u8; 4],
        _: u16,
        data: &[u8],
    ) -> Result<(), SendError> {
        assert!(data.len() <= wire::MAX_DATA);
        self.attempts += 1;
        if self.refill > 0 {
            self.refill -= 1;
            let h = Header {
                kind: wire::SEND,
                len: 0,
                port: self.bound[slot][i],
                peer: [203, 0, 113, 9],
                peer_port: 50123,
            };
            assert_eq!(u::FROM_GUEST.push(&h.encode()), wire::HEADER);
        }
        if self.full {
            Err(SendError::Full)
        } else {
            Ok(())
        }
    }
    fn recv(&mut self, _: usize, _: usize, out: &mut [u8]) -> Option<(usize, [u8; 4], u16)> {
        if self.flood {
            // Simulate core 0 concurrently consuming every published packet.
            let mut scratch = [0; wire::MAX];
            while u::TO_GUEST.pop(&mut scratch) > 0 {}
            if self.receives == 4096 {
                return None;
            }
            self.receives += 1;
            return Some((0, [203, 0, 113, 9], 50001));
        }
        let bytes = self.incoming.take()?;
        let n = bytes.len().min(out.len());
        out[..n].copy_from_slice(&bytes[..n]);
        Some((n, [203, 0, 113, 9], 50001))
    }
}
fn command(n: &mut Nwp, now: u64, op: u16, data: &[u8]) {
    for b in wlan::H2N_SYNC
        .to_le_bytes()
        .into_iter()
        .chain(op.to_le_bytes())
        .chain((data.len() as u16).to_le_bytes())
        .chain(data.iter().copied())
    {
        n.byte(now, b);
    }
}
fn drain(n: &mut Nwp, now: u64) {
    // Bounded work even when a malformed command fills the response queue.
    for _ in 0..64 {
        if !n.irq() {
            break;
        }
        for b in wlan::CNYS.to_le_bytes() {
            n.byte(now, b);
        }
        let h: Vec<_> = (0..16).map(|_| n.byte(now, 255)).collect();
        // A truncated host command can still be consuming these clocks.
        // Hardware reset below is the recovery boundary for that case.
        if h[..4] != wlan::N2H_SYNC.to_le_bytes() {
            return;
        }
        let len = u16::from_le_bytes([h[6], h[7]]) as usize;
        assert!((8..=4096).contains(&len));
        for _ in 0..len - 8 {
            n.byte(now, 255);
        }
    }
}
#[test]
fn fuzz_spi_socket_commands_guest_frames_and_backpressure() {
    let mut f = Fuzz(0x705_554450);
    let mut n = Nwp::new();
    n.set_lan(Some(Lan {
        ip: [203, 0, 113, 1],
        mask: [255, 255, 255, 0],
        gateway: [203, 0, 113, 2],
        dns: [203, 0, 113, 2],
    }));
    n.pins(0, false, true);
    n.pins(1, true, true);
    let mut p = u::Ports::new();
    let mut m = Mock::default();
    let mut scratch = [0; wire::MAX];
    let ops = [
        0x9401, 0x9402, 0x9404, 0x9407, 0x9408, 0x940b, 0x940d, 0x940a, 0x940c, 0x9403, 0x9405,
        0x9c20, 0x8433,
    ];
    for i in 0..cases() {
        let now = (i as u64 + 1) * 100_000_000;
        if i % 32 == 0 {
            n.pins(now, false, true);
            n.pins(now + 1, true, true);
            n.step(now + 2_000_000);
            drain(&mut n, now + 2_000_000);
            command(&mut n, now, 0x9401, &[2, 2, 17, 0]);
            command(
                &mut n,
                now,
                0x9404,
                &[0, 0, 1, 0x20, 0xc3, 0x51, 0, 0, 0, 0, 0, 0],
            );
        }
        let body = f.mutate(&[0xff, 0xff, 1, 0, 0xc3, 0x51, 0, 0, 203, 0, 113, 9], 4096);
        command(&mut n, now, ops[i % ops.len()], &body);
        // Exercise sync hunt, truncated headers/bodies, and oversized wire lengths.
        if i % 17 == 0 {
            for b in f.mutate(&wlan::H2N_SYNC.to_le_bytes(), 128) {
                n.byte(now, b);
            }
        }
        n.step(now + 3_000_000);
        drain(&mut n, now + 3_000_000);
        for _ in 0..64 {
            let count = n.take_frame(&mut scratch);
            if count == 0 {
                break;
            }
            assert!(count <= wire::MAX);
            u::FROM_GUEST.push(&scratch[..count]);
        }
        let mut h = Header {
            kind: wire::SEND,
            len: 0,
            port: 50001,
            peer: [203, 0, 113, 9],
            peer_port: 50001,
        };
        let count = wire::put(&mut scratch, h, &body[..body.len().min(wire::MAX_DATA)]);
        let raw = f.mutate(&scratch[..count], wire::MAX);
        u::FROM_GUEST.push(&raw);
        m.full = i % 3 == 0;
        m.incoming = Some(body[..body.len().min(wire::MAX_DATA)].to_vec());
        let before = m.attempts;
        p.step(&mut m);
        if m.full {
            assert!(
                m.attempts - before <= 1,
                "full socket gets one attempt per pass"
            );
        }
        // Arbitrary host-side datagrams including RS-BA1 length/kind mutations.
        h.kind = wire::RECV;
        h.len = body.len() as u16;
        n.feed(now, h, &body);
        while u::TO_GUEST.len() >= wire::HEADER {
            assert_eq!(u::TO_GUEST.pop(&mut scratch[..wire::HEADER]), wire::HEADER);
            let h = Header::decode(&scratch[..wire::HEADER]).unwrap();
            let count = h.len as usize;
            assert_eq!(u::TO_GUEST.pop(&mut scratch[..count]), count);
            n.feed(now, h, &scratch[..count]);
        }
    }
    // Discard corrupt partial frames, release a deferred send and prove progress.
    while u::FROM_GUEST.pop(&mut scratch) > 0 {}
    m.full = false;
    p.step(&mut m);
    let ports = m.bound.map(|interfaces| interfaces[0]);
    for port in ports {
        let h = Header {
            kind: wire::UNBIND,
            len: 0,
            port,
            peer: [0; 4],
            peer_port: 0,
        };
        let count = wire::put(&mut scratch, h, &[]);
        u::FROM_GUEST.push(&scratch[..count]);
    }
    p.step(&mut m);
    let h = Header {
        kind: wire::BIND,
        len: 0,
        port: 50123,
        peer: [0; 4],
        peer_port: 0,
    };
    let count = wire::put(&mut scratch, h, &[]);
    u::FROM_GUEST.push(&scratch[..count]);
    p.step(&mut m);
    let count = wire::put(
        &mut scratch,
        Header {
            kind: wire::SEND,
            peer: [203, 0, 113, 9],
            peer_port: 50123,
            ..h
        },
        b"read-only mock",
    );
    u::FROM_GUEST.push(&scratch[..count]);
    let before = m.attempts;
    p.step(&mut m);
    assert_eq!(m.attempts, before + 1);
    assert_eq!(u::FROM_GUEST.len(), 0);
    // Simulate a producer that replenishes every frame as it is consumed.
    // One pass must return even though there is always another frame ready.
    m.refill = 4096;
    u::FROM_GUEST.push(&scratch[..count]);
    let before = m.attempts;
    p.step(&mut m);
    assert_eq!(
        m.attempts,
        before + 1,
        "newly published frames wait for the next pass"
    );
    assert_eq!(u::FROM_GUEST.len(), wire::HEADER);
    while u::FROM_GUEST.pop(&mut scratch) > 0 {}
    m.refill = 0;
    m.flood = true;
    p.step(&mut m);
    assert!(
        m.receives <= 32768 / wire::HEADER,
        "concurrent receiver cannot prolong a pass"
    );
    while u::TO_GUEST.pop(&mut scratch) > 0 {}
}
