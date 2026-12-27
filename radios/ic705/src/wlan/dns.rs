//! 705E140's sl_NetAppDnsGetHostByName (0x20255d54): descriptor is
//! NameLen(u16), Family(u8), padding; name follows. A 0x1c20 status of
//! zero makes the driver wait for 0x1820: status(i16), pad, IPv4(u32).
use super::*;
use hv_core::guestnet as g;

fn result(status: i16, ip: [u8; 4]) -> Msg {
    let mut a = [0; 8];
    a[..2].copy_from_slice(&status.to_le_bytes());
    a[4..8].copy_from_slice(&number(ip));
    Msg::new(0x1820, &a)
}
impl Nwp {
    pub(super) fn dns_command(&mut self, op: u16) -> bool {
        if op != 0x9c20 { return false; }
        let d = &self.desc[..self.desc_len];
        let n = u16_at(d, 0) as usize;
        let valid = d.get(2) == Some(&2) && n > 0 && n <= 253 && n <= d.len().saturating_sub(4);
        if !valid || self.net.dns_pending.is_some() {
            self.send(sock_rsp(op, -22, 0));
            return true;
        }
        let mut name = [0; 253];
        name[..n].copy_from_slice(&d[4..4+n]);
        self.send(sock_rsp(op, 0, 0));
        if self.net.lan.is_none() {
            self.send(result(-161, [0; 4]));
        } else {
            let token = self.net.next_token();
            if self.net.frame(Header { kind: g::DNS, len: 0, port: token, peer: [0; 4], peer_port: 0 }, &name[..n]) {
                self.net.dns_pending = Some(token);
            } else { self.send(result(-161, [0; 4])); }
        }
        true
    }
    pub(super) fn dns_feed(&mut self, now: u64, h: Header) -> bool {
        if h.kind != g::DNS_RESULT { return false; }
        if self.net.dns_pending == Some(h.port) {
            self.net.dns_pending = None;
            self.send(result(h.peer_port as i16, h.peer));
            self.arm(now);
        }
        true
    }
}
