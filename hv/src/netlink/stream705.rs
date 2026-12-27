//! The IC-705's timer path uses one mux for all of port A's clients.
use bcm2710_net::civ705::{Mux, LINKS};
use input::deck::{Lit, Mapping};

// Keep the byte-mover boundary shared with netlink.rs's other radio builds.
pub trait Port {
    fn civ_room(&self) -> usize;
    fn civ_feed(&mut self, data: &[u8]) -> usize;
    fn civ_take(&mut self) -> Option<u8>;
}
struct Radio<'a, P>(&'a mut P);
impl<P: Port> bcm2710_net::civ705::Port for Radio<'_, P> {
    fn civ_room(&self) -> usize { self.0.civ_room() }
    fn civ_feed(&mut self, data: &[u8]) -> usize { self.0.civ_feed(data) }
    fn civ_take(&mut self) -> Option<u8> { self.0.civ_take() }
}
#[allow(dead_code)] // Compatibility with netlink.rs's other byte mover.
pub trait Client {
    fn read(&self, out: &mut [u8]) -> usize;
    fn room(&self) -> usize;
    fn write(&self, data: &[u8]) -> usize;
}
pub struct Stream { next_ns: u64, mapping: Option<&'static Mapping>, receiver: bool, mux: Mux }
impl Stream {
    pub const fn new(mapping: Option<&'static Mapping>) -> Self {
        Self { next_ns: 0, mapping, receiver: false, mux: Mux::new() }
    }
    pub fn restart(&mut self) { self.next_ns = 0; self.mux = Mux::new(); }
    pub fn receiver_reads(&mut self, enabled: bool) { self.receiver = enabled; self.mux.receiver_reads(enabled); }
    pub fn tuning(&self) -> (Option<u64>, Option<u8>) { self.mux.tuning() }
    pub fn due(&mut self, now_ns: u64) -> bool {
        if now_ns < self.next_ns { return false; }
        self.next_ns = now_ns + 1_000_000;
        true
    }
    pub fn service(&mut self, board: &mut impl Port, _: &impl Client, now_ns: u64, page: u8,
                   _: &mut [u8], publish: &mut impl FnMut(usize, Option<Lit>)) -> (u64, u64) {
        self.mux.service(&mut Radio(board), &LINKS, now_ns / 1_000_000, self.mapping.or(if self.receiver { Some(&input::deck::IC705) } else { None }), page, publish)
    }
}
