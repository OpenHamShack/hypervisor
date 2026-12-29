//! External CI-V wires; all command, echo and transceive policy is firmware.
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
    pub const fn index(self) -> usize {
        match self {
            Self::Remote => 0,
            Self::Usb => 1,
        }
    }
    pub const fn scif(self) -> usize {
        match self {
            Self::Remote => 3,
            Self::Usb => 6,
        }
    }
    pub const fn busy_port(self) -> usize {
        self.index()
    }
    pub const fn irq(self) -> u32 {
        match self {
            Self::Remote => 3,
            Self::Usb => 7,
        }
    }
}
pub const BYTES: usize = 2048;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Serial {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    guard: tx_guard::CivStream,
    input: Fifo<BYTES>,
    output: Fifo<BYTES>,
    next: Option<u64>,
    bits: u16,
    remaining: u8,
    bit_ns: u64,
    active: Option<u8>,
    pub high: bool,
    pub lost: u64,
}
impl Serial {
    pub fn new() -> Self {
        Self {
            guard: tx_guard::CivStream::new(),
            input: Fifo::new(),
            output: Fifo::new(),
            next: None,
            bits: 0,
            remaining: 0,
            bit_ns: 0,
            active: None,
            high: true,
            lost: 0,
        }
    }
    pub fn room(&self) -> usize {
        BYTES - self.input.len()
    }
    /// Main's firmware picks the frames for its own CI-V address, as on
    /// the radio; see `tx_guard::CivStream::feed_any_address` for why the
    /// model no longer reads that address itself.
    pub fn feed(&mut self, data: &[u8]) -> usize {
        self.guard
            .feed_any_address(data, 0x98, self.room(), |frame| {
                for &b in frame {
                    assert!(self.input.push(b));
                }
            })
    }
    pub fn take(&mut self) -> Option<u8> {
        self.output.pop()
    }
    pub fn capture(&mut self, byte: u8) {
        if !self.output.push(byte) {
            self.lost += 1;
        }
    }
    pub fn session(&mut self) {
        self.guard = tx_guard::CivStream::new();
        self.input.clear();
        self.output.clear();
        // A character already on the wire finishes across disconnect.
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        self.next
    }
    pub fn receiving(&self) -> bool {
        self.next.is_some()
    }
    /// UART pacing plus 8N1 transitions for the firmware's busy/Auto IRQs.
    pub fn step(&mut self, uart: &mut Scif, now: u64, start: bool) -> (bool, Option<u8>) {
        let mut completed = None;
        if self.next.is_some_and(|due| due <= now) {
            self.high = self.bits & 1 != 0;
            self.bits >>= 1;
            self.remaining -= 1;
            self.next = (self.remaining != 0).then_some(now + self.bit_ns);
            if self.remaining == 0 {
                completed = self.active.take();
            }
        }
        if start && self.next.is_none() && uart.rx_backlog() < LINE_DEPTH
            && let Some(b) = self.input.pop() {
            assert!(uart.rx_push(now, b));
            self.active = Some(b);
            self.bit_ns = (uart.byte_time_ns() / 10).max(1);
            self.high = false;
            self.bits = b as u16 | (3 << 8);
            self.remaining = 10;
            self.next = Some(now + self.bit_ns);
            return (true, completed);
        }
        (false, completed)
    }
}
