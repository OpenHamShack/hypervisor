//! Golden bytes captured from base/icomhv's server, with invented credentials,
//! CI-V and PCM only. Covers all three streams without a real NIC or radio.
mod common;
use common::*;
use rsba1::{AUDIO, CONTROL, Datagram, SERIAL, Server};

fn drain(s: &mut Server, trace: &mut Vec<u8>) -> Vec<Datagram> {
    let replies = take(s);
    for d in &replies {
        trace.extend(d.port.to_be_bytes());
        trace.extend((d.data().len() as u16).to_be_bytes());
        trace.extend(d.data());
    }
    replies
}
fn handshake(s: &mut Server, c: &mut Client, k: usize, trace: &mut Vec<u8>) {
    let p = packet(16, 3, 0, c.sid[k], 0);
    c.send(s, k, &p, 0);
    c.send(s, k, &p, 0);
    let r = drain(s, trace);
    c.remote[k] = u32::from_be_bytes(r[0].data()[8..12].try_into().unwrap());
    let p = c.base(k, 16, 6, 1);
    c.send(s, k, &p, 0);
    c.send(s, k, &p, 0);
    drain(s, trace);
}
fn transcript() -> Vec<u8> {
    let mut s = server();
    let mut c = Client::new(42, 0);
    let mut trace = Vec::new();
    handshake(&mut s, &mut c, 0, &mut trace);
    let p = c.login();
    c.send(&mut s, 0, &p, 0);
    let r = drain(&mut s, &mut trace);
    c.token.copy_from_slice(&r[0].data()[26..32]);
    for op in [2, 5] {
        let p = c.control(64, op);
        c.send(&mut s, 0, &p, 0);
        for d in drain(&mut s, &mut trace) {
            if d.data().len() == 168 {
                c.id.copy_from_slice(&d.data()[66..82]);
            }
        }
    }
    let mut p = c.control(144, 3);
    p[32..48].copy_from_slice(&c.id);
    p[64..70].copy_from_slice(b"IC-705");
    p[96..112].copy_from_slice(&USER);
    p[112..116].copy_from_slice(&[1, 0, 4, 4]);
    p[116..120].copy_from_slice(&48000u32.to_be_bytes());
    p[120..124].copy_from_slice(&48000u32.to_be_bytes());
    p[124..128].copy_from_slice(&(SERIAL as u32).to_be_bytes());
    p[128..132].copy_from_slice(&(AUDIO as u32).to_be_bytes());
    p[134..136].copy_from_slice(&300u16.to_be_bytes());
    c.send(&mut s, 0, &p, 0);
    drain(&mut s, &mut trace);
    handshake(&mut s, &mut c, 1, &mut trace);
    let p = c.serial(Some(true), &[]);
    c.send(&mut s, 1, &p, 0);
    drain(&mut s, &mut trace);
    let p = c.serial(None, READ);
    c.send(&mut s, 1, &p, 1);
    assert_eq!(civ(&mut s), READ);
    s.write_civ(READ);
    s.write_civ(ANSWER);
    s.poll(1);
    drain(&mut s, &mut trace);
    for body in [
        &[7, 0xd0][..],
        &[0x29, 1, 3],
        &[0x1c, 0, 1],
        &[0x27, 0x11, 1],
    ] {
        let f = [vec![0xfe, 0xfe, 0x94, 0xe0], body.to_vec(), vec![0xfd]].concat();
        let p = c.serial(None, &f);
        c.send(&mut s, 1, &p, 2);
        let _ = civ(&mut s);
        s.poll(2);
        drain(&mut s, &mut trace);
    }
    let wave = [
        vec![0xfe, 0xfe, 0xe0, 0x94, 0x27, 0],
        (0..500).map(|i| (i % 128) as u8).collect(),
        vec![0xfd],
    ]
    .concat();
    s.write_civ(&wave);
    s.poll(3);
    drain(&mut s, &mut trace);
    let peer = rsba1::Peer {
        port: AUDIO,
        ..c.peer
    };
    s.receive(3, AUDIO, peer, &packet(16, 3, 0, 55, 0));
    let r = drain(&mut s, &mut trace);
    let sid = u32::from_be_bytes(r[0].data()[8..12].try_into().unwrap());
    s.receive(3, AUDIO, peer, &packet(16, 6, 1, 55, sid));
    drain(&mut s, &mut trace);
    s.write_audio(23, &core::array::from_fn(|n| n as i16 * 13 - 6000));
    drain(&mut s, &mut trace);
    s.receive(24, AUDIO, peer, &packet(16, 1, 1, 55, sid));
    drain(&mut s, &mut trace);
    let p = c.control(64, 5);
    c.send(&mut s, 0, &p, 25);
    drain(&mut s, &mut trace);
    s.poll(1001);
    drain(&mut s, &mut trace);
    let p = c.serial(Some(false), &[]);
    c.send(&mut s, 1, &p, 1002);
    let p = c.control(64, 1);
    c.send(&mut s, 0, &p, 1003);
    drain(&mut s, &mut trace);
    s.receive(1004, CONTROL, c.peer, &packet(16, 3, 0, c.sid[0], 0));
    drain(&mut s, &mut trace);
    trace
}

#[test]
fn default_7300_is_byte_identical_to_the_base_server() {
    let golden: Vec<u8> = include_str!("fixtures/7300-wire.hex")
        .split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect();
    assert_eq!(transcript(), golden);
}
