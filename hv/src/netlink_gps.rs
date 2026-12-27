//! Guest-side GPS delivery cursors. The physical USB endpoint serves guest 0;
//! snapshot consumption and DATA reconnect state belong to its NetLink.
use bcm2710_net::{
    gps::{Shared, Snapshot},
    links::Link,
};

pub struct State {
    seen: u32,
    raw_seen: u32,
}
impl State {
    pub const fn new() -> Self {
        Self {
            seen: 0,
            raw_seen: 0,
        }
    }
    pub fn snapshot(&mut self, source: &Shared) -> Option<Snapshot> {
        source.take(&mut self.seen)
    }
    pub fn raw(&mut self, stream: &Link<4096, 1>, out: &mut [u8]) -> usize {
        stream.change(&mut self.raw_seen);
        stream.receive(out)
    }
}
