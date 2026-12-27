//! HRM1016's SCIF4 control peer, powered but with no paired devices.
//! See notes/ic705-bt.md for evidence, limits and private selector bindings.
mod bindings;
pub use bindings::Bindings;

// Public CI-V delimiters. This vendor link has a tag and command, not the
// external CI-V port's destination/source addresses or HCI H4 packet types.
const START: u8 = 0xfe;
const END: u8 = 0xfd;
const ESCAPE: u8 = 0xff;
const CAP: usize = 160;
const DEPTH: usize = 4;
const REPLY_NS: u64 = 2_000_000;
const BOOT_NS: u64 = 100_000_000;
const SEARCH_NS: u64 = 1_000_000_000;

// Model-owned identity; neither a physical module's address nor Icom's version.
const ADDRESS: [u8; 6] = [0x02, 0, 0, 0, 0, 1];
const VERSION: &[u8] = b"IHV BT 1.0      ";
const DEFAULT_NAME: &[u8] = b"IHV IC-705";

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Reply {
    bytes: [u8; CAP],
    len: usize,
    at: u64,
}
const EMPTY: Reply = Reply {
    bytes: [0; CAP],
    len: 0,
    at: 0,
};

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Bluetooth {
    bindings: Option<Bindings>,
    running: bool,
    boot: Option<u64>,
    search: Option<u64>,
    input: [u8; CAP],
    used: usize,
    receiving: bool,
    escaped: bool,
    queue: [Reply; DEPTH],
    head: usize,
    queued: usize,
    sent: usize,
    name: [u8; 16],
    name_len: usize,
    pub commands: u64,
    pub replies: u64,
    pub searches: u64,
    pub malformed: u64,
    pub unsupported: u64,
    pub dropped: u64,
}

impl Bluetooth {
    pub const fn new() -> Self {
        Self {
            bindings: None,
            running: false,
            boot: None,
            search: None,
            input: [0; CAP],
            used: 0,
            receiving: false,
            escaped: false,
            queue: [EMPTY; DEPTH],
            head: 0,
            queued: 0,
            sent: 0,
            name: [0; 16],
            name_len: 0,
            commands: 0,
            replies: 0,
            searches: 0,
            malformed: 0,
            unsupported: 0,
            dropped: 0,
        }
    }

    /// Bind once the decompressed guest is available. Unknown code stays silent.
    pub fn bind(&mut self, mem: &mut dyn hv_core::mmio::GuestMem) {
        if self.bindings.is_none() {
            self.bindings = Bindings::load(mem);
        }
    }

    /// P4_10 power, P4_11 reset release. Reset discards both partial frames
    /// and pending events; the no-pair identity survives a software reset.
    pub fn pins(&mut self, now: u64, power: bool, released: bool) {
        let running = power && released;
        if self.running == running {
            return;
        }
        self.running = running;
        self.used = 0;
        self.receiving = false;
        self.escaped = false;
        self.queued = 0;
        self.sent = 0;
        self.search = None;
        self.boot = self.ready().then_some(now + BOOT_NS);
    }

    pub fn ready(&self) -> bool {
        self.running && self.bindings.is_some()
    }

    /// Never generates a link, audio, CI-V data or keying event.
    pub fn cpu_byte(&mut self, now: u64, byte: u8) {
        if !self.ready() {
            return;
        }
        if byte == START {
            self.receiving = true;
            self.used = 0;
            self.escaped = false;
        } else if !self.receiving {
            // Ignore bytes outside a frame, including HCI H4 traffic.
        } else if byte == END {
            self.receiving = false;
            if self.escaped || self.used < 2 {
                self.malformed += 1;
                return;
            }
            self.command(now);
        } else if self.escaped {
            self.escaped = false;
            if byte > 15 {
                self.receiving = false;
                self.malformed += 1;
                return;
            }
            self.push_input(0xf0 | byte);
        } else if byte == ESCAPE {
            self.escaped = true;
        } else if byte >= 0xfa {
            self.receiving = false;
            self.malformed += 1;
        } else {
            self.push_input(byte);
        }
    }

    fn push_input(&mut self, byte: u8) {
        if self.used == CAP {
            self.receiving = false;
            self.malformed += 1;
        } else {
            self.input[self.used] = byte;
            self.used += 1;
        }
    }

    #[allow(clippy::if_same_then_else)] // two opcodes answered alike; separate arms read against the protocol table
    fn command(&mut self, now: u64) {
        let Some(b) = self.bindings else { return };
        if self.input[0] != b.tag {
            self.unsupported += 1;
            return;
        }
        let op = self.input[1];
        let n = self.used - 2;
        self.commands += 1;
        let at = now + REPLY_NS;
        if op == b.init && n == 0 {
            self.search = None;
            self.reply(at, op, &[]);
        } else if op == b.enable && n == 1 {
            let value = self.input[2];
            self.reply(at, op, &[value]);
        } else if op == b.configure && n == 4 {
            self.reply(at, op, &[]);
        } else if op == b.version && n == 0 {
            self.reply(at, op, VERSION);
        } else if op == b.info && n == 0 {
            let mut data = [0; 32];
            data[..6].copy_from_slice(&ADDRESS);
            // No remote class or connected profile; optional fields clear.
            let name = if self.name_len == 0 {
                DEFAULT_NAME
            } else {
                &self.name[..self.name_len]
            };
            data[11..11 + name.len()].copy_from_slice(name);
            let len = 11 + name.len();
            self.reply(at, op, &data[..len]);
        } else if op == b.name && n <= 16 {
            self.name[..n].copy_from_slice(&self.input[2..self.used]);
            self.name_len = n;
            self.reply(at, op, &[0, 0]);
        } else if (op == b.data_mode || op == b.profile_mask) && n == 1 {
            // Local module policy. No acknowledgement is consumed by the
            // driver, and no connected peer exists to carry any data.
        } else if op == b.counts && n == 0 {
            self.reply(at, op, &[0, 0]);
        } else if op == b.pairs && n == 0 {
            self.reply(at, op, &[0, 0]);
        } else if op == b.link && n == 1 {
            // A failed lookup, followed by the requested profile selector.
            // Success would require a peer address: none exists here.
            let profile = self.input[2];
            self.reply(at, op, &[1, profile]);
        } else if op == b.search && n == 1 {
            self.searches += 1;
            self.search = Some(now + SEARCH_NS);
        } else if op == b.stop && n == 0 {
            self.search = None;
            self.reply(at, b.search_end, &[0]);
        } else {
            // In particular, never acknowledge an arbitrary connect/pair/data
            // or headset control request as a successful connection.
            self.unsupported += 1;
        }
    }

    fn reply(&mut self, at: u64, op: u8, data: &[u8]) {
        if self.queued == DEPTH {
            self.dropped += 1;
            return;
        }
        let Some(b) = self.bindings else { return };
        let mut frame = EMPTY;
        frame.at = at;
        frame.bytes[..3].copy_from_slice(&[START, b.tag, op]);
        frame.len = 3;
        for &v in data {
            let n = if v >= 0xfa { 2 } else { 1 };
            if frame.len + n + 1 > CAP {
                self.dropped += 1;
                return;
            }
            if n == 2 {
                frame.bytes[frame.len] = ESCAPE;
                frame.len += 1;
            }
            frame.bytes[frame.len] = if n == 2 { v & 15 } else { v };
            frame.len += 1;
        }
        frame.bytes[frame.len] = END;
        frame.len += 1;
        self.queue[(self.head + self.queued) % DEPTH] = frame;
        self.queued += 1;
        self.replies += 1;
    }

    pub fn step(&mut self, now: u64) {
        let Some(b) = self.bindings else { return };
        if self.boot.is_some_and(|at| at <= now) {
            self.boot = None;
            self.reply(now, b.ready, &[0]);
            self.reply(now, b.configure, &[]);
        }
        if self.search.is_some_and(|at| at <= now) {
            self.search = None;
            self.reply(now, b.search_end, &[0]);
        }
    }

    pub fn next_event_ns(&self, room: bool) -> Option<u64> {
        [
            self.boot,
            self.search,
            if room && self.queued != 0 {
                Some(self.queue[self.head].at)
            } else {
                None
            },
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// Board limits bytes queued onto SCIF4; the UART supplies wire pacing.
    pub fn take(&mut self, now: u64) -> Option<u8> {
        if self.queued == 0 || now < self.queue[self.head].at {
            return None;
        }
        let frame = &self.queue[self.head];
        let byte = frame.bytes[self.sent];
        self.sent += 1;
        if self.sent == frame.len {
            self.head = (self.head + 1) % DEPTH;
            self.queued -= 1;
            self.sent = 0;
        }
        Some(byte)
    }
}

#[cfg(test)]
pub(crate) mod tests;
