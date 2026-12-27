//! The two external serial wires. No CI-V replies, USB echo, linking or
//! menu policy is implemented here: those are the stock firmware's work.
use rza1::{
    fifo::Fifo,
    scif::{LINE_DEPTH, Scif},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    Remote,
    Usb,
}
impl Port {
    pub const ALL: [Self; 2] = [Self::Remote, Self::Usb];
    pub const fn scif(self) -> usize {
        match self {
            Self::Remote => 0,
            Self::Usb => 1,
        }
    }
    pub const fn busy_bit(self) -> u32 {
        match self {
            Self::Remote => 11,
            Self::Usb => 12,
        }
    }
    pub const fn irq(self) -> u32 {
        match self {
            Self::Remote => 3,
            Self::Usb => 4,
        }
    }
}

pub const BYTES: usize = 512;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Serial {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    guard: tx_guard::CivStream,
    input: Fifo<BYTES>,
    output: Fifo<BYTES>,
    /// 8N1 receive waveform, including start/stop, for busy/Auto detection.
    bits: u16,
    active: Option<u8>,
    remaining: u8,
    next: Option<u64>,
    bit_ns: u64,
    pub high: bool,
    pub received: u64,
    pub sent: u64,
    pub lost: u64,
}
impl Serial {
    pub fn new() -> Self {
        Self {
            guard: tx_guard::CivStream::new(),
            input: Fifo::new(),
            output: Fifo::new(),
            bits: 0,
            active: None,
            remaining: 0,
            next: None,
            bit_ns: 0,
            high: true,
            received: 0,
            sent: 0,
            lost: 0,
        }
    }
    pub fn room(&self) -> usize {
        BYTES - self.input.len()
    }
    pub fn feed(&mut self, data: &[u8]) -> usize {
        self.guard.feed(data, 0x94, self.room(), |frame| {
            for &b in frame {
                assert!(self.input.push(b));
            }
        })
    }
    pub fn take(&mut self) -> Option<u8> {
        self.output.pop()
    }
    /// Emulator/test-only raw ingress (`tx-trace`): push one byte straight
    /// onto the firmware's receive FIFO - the queue `feed` reaches only for
    /// frames `tx_guard::CivStream` admits. The physical SCIF0 wire carries
    /// every byte to the firmware's UART unconditionally; the guard models a
    /// protection on hv's network bridge, not a part of the radio, so a
    /// desktop driver test that has no such transport injects here to reach
    /// the stock CI-V parser directly (e.g. the 1C/1A-06 TX frames the guard
    /// drops for 0x94). Returns false when the FIFO is full.
    #[cfg(feature = "tx-trace")]
    pub fn inject(&mut self, b: u8) -> bool {
        self.input.push(b)
    }
    /// Drop incomplete/queued input belonging to the previous host. Bytes
    /// already on the UART wire finish, as on an unplugged serial bridge.
    pub fn new_session(&mut self) {
        self.guard = tx_guard::CivStream::new();
        self.input.clear();
        self.output.clear();
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        self.next
    }
    pub fn receiving(&self) -> bool {
        self.next.is_some()
    }
    pub fn capture(&mut self, b: u8) {
        self.sent += 1;
        if !self.output.push(b) {
            self.lost += 1;
        }
    }
    /// Start/finish a character; the board wires its completed bus byte
    /// to the connected connector(s). No protocol-level echo is generated.
    pub fn step_rx(&mut self, s: &mut Scif, now: u64, allow_start: bool) -> (bool, Option<u8>) {
        let mut completed = None;
        if self.next.is_some_and(|t| t <= now) {
            self.high = self.bits & 1 != 0;
            self.bits >>= 1;
            self.remaining -= 1;
            self.next = if self.remaining == 0 {
                None
            } else {
                Some(now + self.bit_ns)
            };
            if self.remaining == 0 {
                completed = self.active.take();
            }
        }
        if allow_start && self.next.is_none() && s.rx_backlog() < LINE_DEPTH
            && let Some(b) = self.input.pop() {
            assert!(s.rx_push(now, b));
            self.received += 1;
            self.active = Some(b);
            self.bit_ns = (s.byte_time_ns() / 10).max(1);
            self.high = false;
            self.bits = b as u16 | (1 << 8) | (1 << 9);
            self.remaining = 10;
            self.next = Some(now + self.bit_ns);
            return (true, completed);
        }
        (false, completed)
    }
}
