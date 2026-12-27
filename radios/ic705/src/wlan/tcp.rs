//! Stream descriptors follow 705E140 sl_Listen (0x202574dc), sl_Accept
//! (0x20257520), sl_Send (0x2025742c) and sl_Recv (0x20257800).
//! Accept: synchronous status, then 0x1003 with the 12-byte IPv4 address
//! descriptor (StatusOrLen = child, Sd = listener). Recv: 0x100a with a
//! four-byte length/sd/flags descriptor. Send has no immediate response.
use super::*;
use hv_core::guestnet as g;

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct Stream {
    pub token: u16,
    pub ready: u16,
    pub listening: bool,
    pub listen_wait: bool,
    pub accept: Option<u8>,
}
impl Stream {
    pub const EMPTY: Self = Self { token: 0, ready: 0, listening: false, listen_wait: false, accept: None };
}

impl Net {
    pub(super) fn next_token(&mut self) -> u16 {
        self.token = self.token.wrapping_add(1).max(1);
        self.token
    }
    fn stream_frame(&mut self, kind: u8, sd: usize, arg: u16, data: &[u8]) -> bool {
        self.frame(Header { kind, len: 0, port: self.socks[sd].stream.token, peer: [0; 4], peer_port: arg }, data)
    }
}

fn recv_msg(sd: usize, status: i16, data: &[u8]) -> Msg {
    let mut a = [0; 4 + udpframe::MAX_DATA];
    a[..2].copy_from_slice(&status.to_le_bytes());
    a[2] = sd as u8;
    a[4..4 + data.len()].copy_from_slice(data);
    Msg::new(0x100a, &a[..4 + data.len()])
}

fn accept_msg(sd: usize, status: i16, peer: [u8; 4], port: u16) -> Msg {
    let mut a = [0; 12];
    a[..2].copy_from_slice(&status.to_le_bytes());
    a[2] = sd as u8;
    a[3] = 2;
    a[4..6].copy_from_slice(&port.to_be_bytes());
    a[8..12].copy_from_slice(&peer);
    Msg::new(0x1003, &a)
}

impl Nwp {
    pub(super) fn tcp_feed(&mut self, now: u64, h: Header, data: &[u8]) -> bool {
        if !matches!(h.kind, g::LISTENED | g::ACCEPTED | g::READY | g::DATA | g::ERROR) { return false; }
        let Some(sd) = self.net.socks.iter().position(|s| s.open && s.stream.token == h.port) else { return true; };
        match h.kind {
            g::LISTENED if self.net.socks[sd].stream.listen_wait => {
                self.net.socks[sd].stream.listen_wait = false;
                self.net.socks[sd].stream.listening = h.peer_port == 0;
                self.send(sock_rsp(0x9405, h.peer_port as i16, sd as u8));
            }
            g::ACCEPTED => {
                if let Some(child) = self.net.socks[sd].stream.accept.take() {
                    let status = data.get(..2).map(|v| i16::from_le_bytes([v[0], v[1]])).unwrap_or(-1);
                    if status < 0 { self.net.socks[child as usize] = Sock::default(); }
                    self.net.socks[sd].stream.ready = 0;
                    self.send(accept_msg(sd, if status < 0 { status } else { child as i16 }, h.peer, h.peer_port));
                }
            }
            g::READY => self.net.socks[sd].stream.ready = h.peer_port,
            g::DATA if self.net.socks[sd].recv.take().is_some() => {
                self.net.socks[sd].stream.ready = h.peer_port;
                self.send(recv_msg(sd, data.len() as i16, data));
            }
            g::ERROR => {
                if self.net.socks[sd].recv.take().is_some() {
                    self.send(recv_msg(sd, h.peer_port as i16, &[]));
                }
                // TI socket TX failed: Sd, padding, signed status.
                let mut a = [sd as u8, 0, 0, 0];
                a[2..4].copy_from_slice(&h.peer_port.to_le_bytes());
                self.send(Msg::new(0x100e, &a));
            }
            _ => {}
        }
        self.select_step(now);
        self.arm(now);
        true
    }

    pub(super) fn tcp_command(&mut self, now: u64, op: u16) -> bool {
        if !matches!(op, 0x9403 | 0x9405 | 0x9406 | 0x940a | 0x940c) { return false; }
        let d = &self.desc[..self.desc_len];
        let sd = d.get(if matches!(op, 0x9403 | 0x9405) { 0 } else { 2 }).copied().unwrap_or(255) as usize;
        if sd >= SOCKETS || !self.net.socks[sd].open || self.net.socks[sd].stream.token == 0 {
            if op == 0x940a { self.send(recv_msg(sd, -9, &[])); }
            else if op != 0x940c { self.send(sock_rsp(op, -9, sd as u8)); }
            return true;
        }
        match op {
            0x9405 => {
                let s = self.net.socks[sd];
                if s.port == 0 || s.local || g::reserved(s.port) {
                    self.send(sock_rsp(op, -22, sd as u8));
                } else if s.stream.listening {
                    self.send(sock_rsp(op, 0, sd as u8));
                } else if self.net.stream_frame(g::LISTEN, sd, s.port, &[]) {
                    self.net.socks[sd].stream.listen_wait = true;
                } else { self.send(sock_rsp(op, EAGAIN, sd as u8)); }
            }
            0x9403 => {
                let s = self.net.socks[sd];
                if !s.stream.listening || s.stream.accept.is_some() {
                    self.send(sock_rsp(op, -22, sd as u8));
                } else if s.nonblocking && s.stream.ready & g::READABLE == 0 {
                    self.send(sock_rsp(op, EAGAIN, sd as u8));
                } else if let Some(child) = (1..SOCKETS).find(|&i| !self.net.socks[i].open) {
                    let token = self.net.next_token();
                    if self.net.stream_frame(g::ACCEPT, sd, token, &[]) {
                        self.net.socks[child] = Sock { open: true, port: s.port, stream: Stream { token, ..Stream::EMPTY }, ..Sock::default() };
                        self.net.socks[sd].stream.accept = Some(child as u8);
                        self.send(sock_rsp(op, 0, sd as u8));
                    } else { self.send(sock_rsp(op, EAGAIN, sd as u8)); }
                } else { self.send(sock_rsp(op, -2012, sd as u8)); }
            }
            0x940a => {
                let max = u16_at(d, 0).min(udpframe::MAX_DATA as u16);
                let s = self.net.socks[sd];
                if max == 0 { self.send(recv_msg(sd, 0, &[])); }
                else if s.stream.listening { self.send(recv_msg(sd, -22, &[])); }
                else if (s.nonblocking || d.get(3).copied().unwrap_or(0) & MSG_DONTWAIT != 0) && s.stream.ready & g::READABLE == 0 {
                    self.send(recv_msg(sd, EAGAIN, &[]));
                } else if self.net.stream_frame(g::READ, sd, max, &[]) {
                    self.net.socks[sd].recv = Some(max);
                } else { self.send(recv_msg(sd, EAGAIN, &[])); }
            }
            0x940c => {
                let n = (u16_at(d, 0) as usize).min(self.desc_len.saturating_sub(4));
                let mut data = [0; udpframe::MAX_DATA];
                let ok = n <= data.len() && !self.net.socks[sd].stream.listening;
                if ok { data[..n].copy_from_slice(&self.desc[4..4 + n]); }
                if !ok || !self.net.stream_frame(g::WRITE, sd, 0, &data[..n.min(data.len())]) {
                    let token = self.net.socks[sd].stream.token;
                    self.tcp_feed(now, Header { kind: g::ERROR, len: 0, port: token, peer: [0; 4], peer_port: (-11i16) as u16 }, &[]);
                }
            }
            // Outbound DV-gateway connections are outside this server bridge.
            0x9406 => self.send(sock_rsp(op, -95, sd as u8)),
            _ => {}
        }
        true
    }
}
