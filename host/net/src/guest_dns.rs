//! One asynchronous resolver operation; no guest polling deadline.
use hv_core::{guestnet as g, udpframe::{self, Header}};
use crate::{guest_tcp::emit, guest_udp::{SendError, TO_GUEST}};

pub trait Dns {
    fn dns_start(&mut self, _: &str) -> Result<(), SendError> { Err(SendError::Invalid) }
    fn dns_result(&mut self) -> Option<Result<[u8; 4], SendError>> { None }
    fn dns_cancel(&mut self) {}
}
pub struct Resolver { pending: Option<u16> }
impl Resolver {
    pub const fn new() -> Self { Self { pending: None } }
    pub fn request(&mut self, d: &mut impl Dns, h: Header, name: &[u8]) -> Result<(), usize> {
        if TO_GUEST.free() < udpframe::MAX { return Err(0); }
        if h.kind == g::DNS_CANCEL {
            if self.pending == Some(h.port) { d.dns_cancel(); self.pending = None; }
        } else if h.kind == g::DNS {
            let ok = self.pending.is_none() && core::str::from_utf8(name).ok().is_some_and(|name| d.dns_start(name).is_ok());
            if ok { self.pending = Some(h.port); }
            else { emit(g::DNS_RESULT, h.port, [0;4], (-161i16) as u16, &[]); }
        }
        Ok(())
    }
    pub fn reconfigure(&mut self, d: &mut impl Dns) {
        d.dns_cancel();
        if let Some(id) = self.pending.take() { emit(g::DNS_RESULT, id, [0; 4], (-161i16) as u16, &[]); }
    }
    pub fn step(&mut self, d: &mut impl Dns) -> bool {
        let Some(id) = self.pending else { return false; };
        if TO_GUEST.free() < udpframe::MAX { return false; }
        let Some(result) = d.dns_result() else { return false; };
        self.pending = None;
        let (ip, status) = match result { Ok(ip) => (ip,0), Err(_) => ([0;4],(-161i16) as u16) };
        emit(g::DNS_RESULT, id, ip, status, &[]);
        true
    }
}
