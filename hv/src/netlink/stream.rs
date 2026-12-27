//! Core 0's service clock and CI-V byte mover. Kept free of host registers
//! so the network rings and a rebuilt Board can exercise this path on a host.

use input::civ::Mux;
use input::deck::{Lit, Mapping};

pub trait Port {
    fn civ_room(&self) -> usize;
    fn civ_feed(&mut self, data: &[u8]) -> usize;
    fn civ_take(&mut self) -> Option<u8>;
}

pub trait Client {
    fn read(&self, out: &mut [u8]) -> usize;
    fn room(&self) -> usize;
    fn write(&self, data: &[u8]) -> usize;
}

pub struct Stream {
    next_ns: u64,
    mapping: Option<&'static Mapping>,
    mux: Mux,
    tuning: input::civ::Tuning,
}

impl Stream {
    pub const fn new(mapping: Option<&'static Mapping>) -> Stream {
        Stream { next_ns: 0, mapping, mux: Mux::new(), tuning: input::civ::Tuning::new() }
    }

    /// The guest's clock starts at zero again. A partial reply or a turn
    /// waiting on the old radio cannot finish on the replacement board.
    pub fn restart(&mut self) {
        self.next_ns = 0;
        self.mux = Mux::new();
        self.tuning = input::civ::Tuning::new();
    }

    pub fn receiver_reads(&mut self, enabled: bool) { self.mux.receiver_reads(enabled); }
    pub fn tuning(&self) -> (Option<u64>, Option<u8>) { (self.tuning.hz, self.tuning.mode) }

    pub fn due(&mut self, now_ns: u64) -> bool {
        if now_ns < self.next_ns {
            return false;
        }
        self.next_ns = now_ns + 1_000_000;
        true
    }

    /// Move a bounded pass of bytes. The caller has already observed the
    /// client's session; a board restart keeps that session and its rings.
    pub fn service(&mut self, board: &mut impl Port, client: &impl Client, now_ns: u64, page: u8,
                   buf: &mut [u8], publish: &mut impl FnMut(usize, Option<Lit>)) -> (u64, u64) {
        let Some(m) = self.mapping else {
            let room = board.civ_room().min(buf.len());
            let got = client.read(&mut buf[..room]);
            let sent = board.civ_feed(&buf[..got]);
            let mut k = 0;
            while k < buf.len().min(client.room()) {
                let Some(b) = board.civ_take() else { break };
                buf[k] = b;
                k += 1;
            }
            return (sent as u64, client.write(&buf[..k]) as u64);
        };
        let page = page.min(input::deck::PAGES as u8 - 1);
        let keys = &m.pages[page as usize];
        let now_ms = now_ns / 1_000_000;
        let room = self.mux.client_room().min(buf.len());
        let got = client.read(&mut buf[..room]);
        self.mux.from_client(&buf[..got], now_ms);
        let room = board.civ_room().min(buf.len());
        let k = self.mux.to_radio(now_ms, keys, page, m.civ, &mut buf[..room]);
        let sent = board.civ_feed(&buf[..k]);
        // A frame can come out of the mux whole: leave room for one.
        let mut k = 0;
        while k + 64 < buf.len().min(client.room()) {
            let Some(b) = board.civ_take() else { break };
            self.tuning.feed(b, m.civ);
            self.mux.from_radio(b, now_ms, keys, m.civ, &mut |x| {
                buf[k] = x;
                k += 1;
            }, publish);
        }
        if k + 64 <= buf.len().min(client.room()) {
            self.mux.flush_stalled(now_ms, &mut |x| {
                buf[k] = x;
                k += 1;
            });
        }
        (sent as u64, client.write(&buf[..k]) as u64)
    }
}
