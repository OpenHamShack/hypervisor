//! Standalone QEMU UART wire, using the production Cable and RX policy.
//! No host NIC or network core. The Python peer binds loopback only.
use super::super::*;
use hv_core::{
    bytering::ByteRing,
    udpframe::{self, Header},
};
use ic9700::lan::Cable;

pub struct State {
    cable: Cable,
    out: ByteRing<16384>,
    line: [u8; 3000],
    len: usize,
    overflow: bool,
    frames: u64,
    connected: bool,
    rf_connected: bool,
    rf_frames: u64,
}
impl State {
    pub const fn new() -> Self {
        Self {
            cable: Cable::new(),
            out: ByteRing::new(),
            line: [0; 3000],
            len: 0,
            overflow: false,
            frames: 0,
            connected: false,
            rf_connected: false,
            rf_frames: 0,
        }
    }
}

/// Lines beginning '@' contain BE local port, BE peer port, then a UDP
/// datagram as hex. Every datagram goes through Cable::to_guest's RX filter.
/// '%' accepts only one fixed-size receive-spectrum RFS frame. It enters
/// Board::rf_feed, not guest RAM or the native UDP output queue.
pub fn byte(vm: &mut Vm, c: u8) -> bool {
    let s = &mut vm.sat_test.lan;
    if s.len == 0 && c != b'@' && c != b'%' {
        return false;
    }
    if c != b'\n' {
        if let Some(at) = s.line.get_mut(s.len) {
            *at = c;
            s.len += 1;
        } else {
            s.overflow = true;
        }
        return true;
    }
    let n = core::mem::take(&mut s.len);
    let overflow = core::mem::take(&mut s.overflow);
    let mut data = [0; udpframe::MAX_DATA + 4];
    if overflow || n < 9 || (n - 1) % 2 != 0 || (n - 1) / 2 > data.len() {
        return true;
    }
    for (i, pair) in s.line[1..n].chunks_exact(2).enumerate() {
        let (Some(a), Some(b)) = (super::nibble(pair[0]), super::nibble(pair[1])) else {
            return true;
        };
        data[i] = a * 16 + b;
    }
    let len = (n - 1) / 2;
    if s.line[0] == b'%' {
        // Existing receiver wire: RF, S, receiver, payload length;
        // f64 start/step Hz, u32 count, 475 signed level values.
        if len != 978 || &data[..3] != b"RFS" || data[3] > 1
            || data[4..8] != 970u32.to_le_bytes()
            || data[24..28] != 475u32.to_le_bytes()
        {
            return true;
        }
        if !s.rf_connected {
            s.rf_connected = true;
            vm.board.rf_connect();
        }
        s.rf_frames += 1;
        let ctx = Ctx { now_ns: guest_ns(vm, now()) };
        vm.board.rf_feed(&ctx, &data[..len], &mut guest_ram());
        return true;
    }
    let mut frame = [0; rza1::ether::FRAME_MAX];
    let k = s.cable.to_guest(
        Header {
            kind: udpframe::RECV,
            len: (len - 4) as u16,
            port: u16::from_be_bytes([data[0], data[1]]),
            peer_port: u16::from_be_bytes([data[2], data[3]]),
            peer: [203, 0, 113, 20],
        },
        &data[4..len],
        &mut frame,
    );
    if k != 0 {
        vm.board.lan_feed(&frame[..k], &mut guest_ram());
    }
    true
}

pub fn tick(vm: &mut Vm) {
    vm.board.lan_link(vm.sat_test.lan.connected);
    let s = &mut vm.sat_test.lan;
    s.cable.bind(&s.out);
    let mut frame = [0; rza1::ether::FRAME_MAX];
    let mut reply = [0; rza1::ether::FRAME_MAX];
    for _ in 0..16 {
        let n = vm.board.lan_take(&mut frame);
        if n == 0 {
            break;
        }
        s.frames += 1;
        let k = s.cable.from_guest(&frame[..n], &s.out, &mut reply);
        if k > 0 {
            vm.board.lan_feed(&reply[..k], &mut guest_ram());
        }
    }
    for _ in 0..16 {
        if s.out.len() < udpframe::HEADER {
            break;
        }
        let mut head = [0; udpframe::HEADER];
        s.out.pop(&mut head);
        let Some(h) = Header::decode(&head) else {
            break;
        };
        let mut data = [0; udpframe::MAX_DATA];
        let n = h.len as usize;
        if s.out.pop(&mut data[..n]) != n {
            break;
        }
        if h.kind != udpframe::SEND || h.peer != [203, 0, 113, 20] {
            continue;
        }
        let mut hex = [0; udpframe::MAX_DATA * 2];
        for (i, b) in data[..n].iter().enumerate() {
            hex[2 * i] = b"0123456789abcdef"[(b >> 4) as usize];
            hex[2 * i + 1] = b"0123456789abcdef"[(b & 15) as usize];
        }
        println!(
            "lan: {} {} {}",
            h.port,
            h.peer_port,
            core::str::from_utf8(&hex[..2 * n]).unwrap()
        );
    }
}

pub fn link(vm: &mut Vm, connected: bool) {
    vm.sat_test.lan.connected = connected;
    println!(
        "lan-test: cable {}",
        if connected {
            "connected"
        } else {
            "disconnected"
        }
    );
}

pub fn status(vm: &mut Vm) {
    let ctx = Ctx {
        now_ns: guest_ns(vm, now()),
    };
    let s = &vm.sat_test.lan;
    println!(
        "lan-test: link={} frames={} sent={} received={} refused={} dropped={} rx_spectra={}",
        vm.board.parts.phy.regs.link_up(),
        s.frames,
        s.cable.sent,
        s.cable.received,
        s.cable.refused,
        s.cable.dropped,
        s.rf_frames
    );
    for offset in [0x014, 0x034, 0x408, 0x410, 0x428, 0x430, 0x500] {
        let v = hv_core::mmio::Device::read(&mut vm.board.soc.dev.ether, &ctx, offset, 4);
        println!("lan-test: reg {offset:x} {v:x}");
    }
}
