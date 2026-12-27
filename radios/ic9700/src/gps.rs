//! [DATA] through IC2901 MAX3221 to SCIF5. 9700E150's DATA Function
//! setting is at 0x20481250 (0=off, 1=RTTY, 2=DV, 3=GPS/Weather, 4=CI-V).
//! Own inspection of the supplied firmware: getter 0x2003081c, SCIF5
//! setup 0x200309c0, receiver 0x20030968; no external model source read.
//! The SCIF's baud registers follow GPS Receiver Baud Rate (4800/9600).
use gps::Snapshot;
use rza1::fifo::Fifo;
pub const DATA_SCIF: usize = 5;
pub const DATA_FUNCTION: u32 = 0x2048_1250;
pub const GPS_WEATHER: u8 = 3;
const QUEUE: usize = 4096;
pub struct DataGps {
    bytes: Fifo<QUEUE>,
    connected: bool,
    enabled: bool,
}
impl DataGps {
    pub const fn new() -> Self {
        Self {
            bytes: Fifo::new(),
            connected: false,
            enabled: false,
        }
    }
    pub fn update(&mut self, s: Snapshot) {
        self.connected = s.connected;
        if !s.connected {
            self.bytes.clear();
        }
    }
    pub fn enable(&mut self, enabled: bool) -> bool {
        if enabled == self.enabled {
            return false;
        }
        self.enabled = enabled;
        self.bytes.clear();
        true
    }
    /// Current DATA-jack routing, independent of whether the position has a fix.
    pub fn feed_state(&self) -> &'static str {
        if !self.enabled { "off" } else if !self.connected { "no-device" } else { "enabled" }
    }
    pub fn room(&self) -> usize {
        if !self.enabled || !self.connected {
            QUEUE
        } else {
            QUEUE - self.bytes.len()
        }
    }
    /// Non-GPS functions drain and discard input. A listening jack keeps
    /// byte order, including invalid-fix sentences; no cached replay.
    pub fn feed(&mut self, bytes: &[u8]) -> usize {
        if !self.enabled || !self.connected {
            return bytes.len();
        }
        let n = bytes.len().min(self.room());
        for b in &bytes[..n] {
            self.bytes.push(*b);
        }
        n
    }
    pub fn take(&mut self) -> Option<u8> {
        if self.enabled && self.connected {
            self.bytes.pop()
        } else {
            None
        }
    }
    pub fn next_event_ns(&self, room: bool) -> Option<u64> {
        (self.enabled && self.connected && room && !self.bytes.is_empty()).then_some(0)
    }
}
impl Default for DataGps {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod feed_status_tests {
    #[test]
    fn feed_state_follows_menu_and_receiver_presence() {
        let mut feed=super::DataGps::new();assert_eq!(feed.feed_state(),"off");
        feed.enable(true);assert_eq!(feed.feed_state(),"no-device");
        let mut snapshot=gps::Snapshot::EMPTY;snapshot.connected=true;
        feed.update(snapshot);assert_eq!(feed.feed_state(),"enabled");
        feed.enable(false);assert_eq!(feed.feed_state(),"off");
    }
}
