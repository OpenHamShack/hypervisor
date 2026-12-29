//! The IC-705's WLAN module (a TI CC3120MOD) as its network processor
//! (NWP) looks from RSPI1: enough of TI's SimpleLink host interface for
//! 705E140's WLAN manager to bring the module up, read its version and
//! stop, then carry the firmware's own network services on the host.
//!
//! Why it exists: with nothing on RSPI1, sl_Start waits for ever for the
//! module's first message, the WLAN manager's busy byte (0x20380afa) stays
//! at its start command, and everything that waits for the manager to be
//! idle waits too - Save Setting, power-off, and (the suspect) the SD
//! firmware update, which stopped after "Checking the file".
//!
//! Clean room. Written from a facts sheet on what 705E140 does with the
//! module (icom-hv-inbox ic705-wlan-simplelink-spec.md), TI's public
//! SimpleLink material (the CC3120 programmer's guide SWRU455 and the
//! BSD-licensed host driver's protocol definitions), and 705E140's own
//! code, read for the driver's side of each exchange:
//!
//! - **The wire** (spi_Open 0x20251824, the transfer 0x202515ac): RSPI1
//!   master, mode 0, 8-bit, SPCMD0 0x0700 (SSLKP clear, so SSL drops after
//!   every byte, and SPE stays set between transfers). Up to 8 bytes by
//!   PIO, polling TEND; longer ones by DMA. Reads clock 0xFF. So neither
//!   SSL nor SPE frames anything: the protocol's own sync words do, and
//!   this model parses the byte stream and ignores `select`.
//! - **Pins** (0x2024ee5c power on, 0x2024eec8 off, sl_DeviceEnable
//!   0x20251e84, sl_DeviceDisable 0x20251e98): P2_0 the supply, P2_4 reset
//!   (low = reset), P2_1 nHIB (high = run). Power-on raises all three, but
//!   sl_Start always lowers nHIB, registers its interrupt (clearing its
//!   pending state) and raises nHIB again, so the module boots, as here,
//!   on the edge sl_Start makes.
//! - **The interrupt**: WI_IRQ on P2_5, TINT29 = GIC 445, which
//!   sl_IfRegIntHdlr (0x20251bc8) configures as an edge. The line goes high
//!   when a message waits and low when the host starts reading it (CNYS);
//!   each message gets its own rising edge. A real CC3120's exact level
//!   timing is not known here; the driver needs only the edge.
//! - **Host to NWP**: the sync `21 43 34 12`, opcode (u16, bit 15 set),
//!   length (u16, the padded descriptor and payload), then that many bytes.
//! - **NWP to host**: the host writes CNYS `65 87 78 56`, then reads. Its
//!   header read (0x202531bc) takes 8 bytes, scans them for the sync
//!   `BA DC CD AB` (masking bits 7, 15 and 31), keeps the word after it,
//!   skips a second sync, then reads the 8-byte response header. So a
//!   message here is sync, opcode, length (counting the 8-byte header and
//!   the arguments), the header (TxPoolCnt 16, the rest 0: no WLAN
//!   connection), then the arguments padded to 4.
//! - **Answers**: every command's response is its opcode without bit 15,
//!   with the response descriptor the driver's command table (705E140
//!   0x2033d954-0x2033db40; TI's as well) says it reads, all zero: status
//!   0, success. Three are more than that:
//!   - the INIT_COMPLETE event (0x0008) after nHIB rises, Status 1: the
//!     station role, so command 21's start loop ends at once;
//!   - device get (0x8466) of the general version (set 1, option 12):
//!     the 20-byte SlDeviceVersion_t with the versions 705E140 compares
//!     against its table at 0x20116b58 (FW 2.0.0.0, PHY 2.2.0.7,
//!     NWP 3.17.0.4); anything else differs and the radio asks for a WLAN
//!     firmware update;
//!   - stop (0x8473): the response, then the STOP event (0x0073).
//!
//! Commands with no immediate response in the protocol (send, sendto,
//! recvfrom: their answers are async socket events) get none.
//!
//! **The network** (stage 2, sock.rs): once the board has an address for
//! the module (`set_lan`, the Pi's own), a station connect is answered
//! with the connected event and the address, and the firmware's UDP
//! sockets run: socket, bind, setsockopt, select, recvfrom, sendto and
//! close. Datagrams for the host go out as `hv_core::udpframe` frames
//! (`take_frame`) and come back by `feed`; loopback ones (the driver's
//! own select control socket on 127.0.0.1) stay inside. Without an
//! address nothing ever connects, as in stage 1.
//!
//! AP role, TCP listeners/streams and DNS extend that same frame bridge
//! (sock/{tcp,dns}.rs). AP startup reports the host's IPv4 address without
//! inventing a station association. Blocking accept/recv/DNS wait for host
//! frames; they add no polling deadlines.
//!
//! Cost: the model only acts on RSPI1 bytes and on its own few deadlines
//! (the boot, and one interrupt edge per message). Once the manager is
//! idle the firmware does not touch RSPI1 and `next_event_ns` is None.

/// From nHIB high to INIT_COMPLETE. A real CC3120 takes a few hundred ms;
/// 705E140 waits seconds for it, and the QEMU stand-in's 50 ms worked
/// (the facts sheet). Kept short so the boot is not slower than it needs.
pub const BOOT_NS: u64 = 50_000_000;

/// From a command's last byte, or the end of the last message read, to the
/// next message's interrupt edge.
pub const TURN_NS: u64 = 50_000;

/// How long a message being read holds back the next one's interrupt. The
/// driver reads every message to its end; if it ever stopped short, the
/// next would otherwise wait for ever.
pub const READ_LIMIT_NS: u64 = 5_000_000;

/// The host's command sync and its read request (CNYS), as the 32-bit
/// little-endian words the wire carries.
pub const H2N_SYNC: u32 = 0x1234_4321;
pub const CNYS: u32 = 0x5678_8765;
/// The NWP's sync before each message.
pub const N2H_SYNC: u32 = 0xabcd_dcba;

/// Flow-control credit in every header: the facts sheet's value, never
/// stalled the driver.
pub const TX_POOL: u8 = 16;

pub const OP_INIT_COMPLETE: u16 = 0x0008;
pub const OP_STOP: u16 = 0x8473;
pub const OP_STOP_EVENT: u16 = 0x0073;
pub const OP_DEVICE_GET: u16 = 0x8466;

/// SL_DEVICE_GENERAL and its version option.
pub const DEVICE_GENERAL: u16 = 1;
pub const DEVICE_GENERAL_VERSION: u16 = 12;

/// INIT_COMPLETE's Status: the low nibble is the role; 1 is station.
pub const ROLE_STATION: u32 = 1;
pub const ROLE_AP: u32 = 3;

/// The versions 705E140 expects (its table at 0x20116b58; releases up to
/// 1.12 expected PHY 2.2.0.6 and NWP 3.11.1.0).
pub const FW_VERSION: [u8; 4] = [2, 0, 0, 0];
pub const PHY_VERSION: [u8; 4] = [2, 2, 0, 7];
pub const NWP_VERSION: [u8; 4] = [3, 17, 0, 4];

/// The response descriptor's length for each command, as the driver reads
/// it (opcode, bytes). 0: no immediate response.
const RESPONSE_DESC: &[(u16, u8)] = &[
    (0x8473, 4),
    (0x8464, 4),
    (0x8465, 8),
    (0x8466, 8),
    (0x84b7, 4),
    (0x8432, 4),
    (0x8433, 8),
    (0x8c80, 4),
    (0x8c83, 4),
    (0x8c84, 4),
    (0x8c85, 4),
    (0x8c86, 4),
    (0x8c87, 4),
    (0x8c8c, 4),
    (0x8c8d, 4),
    (0x8cb4, 4),
    (0x8cb5, 4),
    (0x8cb6, 8),
    (0x9c0a, 4),
    (0x9c61, 4),
    (0x9c0b, 4),
    (0x9c27, 8),
    (0x9401, 4),
    (0x9402, 4),
    (0x9403, 4),
    (0x9404, 4),
    (0x9405, 4),
    (0x9406, 4),
    (0x9407, 4),
    (0x9408, 4),
    (0x9409, 4),
    (0x940a, 0),
    (0x940b, 0),
    (0x940c, 0),
    (0x940d, 0),
];

/// A command not in the table: a 4-byte status, as most have.
const DEFAULT_DESC: u8 = 4;

fn response_desc(op: u16) -> u8 {
    RESPONSE_DESC.iter().find(|&&(o, _)| o == op).map_or(DEFAULT_DESC, |&(_, n)| n)
}

/// One message to the host, whole: sync, header, arguments.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Msg {
    buf: [u8; MSG_MAX],
    len: usize,
}

/// The largest message: the header, a recvfrom's 12-byte descriptor and
/// a whole datagram.
const MSG_MAX: usize = 16 + 12 + hv_core::udpframe::MAX_DATA;
const QUEUE: usize = 16;
/// The largest command: a sendto's descriptor and a whole datagram.
const BODY_MAX: usize = 12 + hv_core::udpframe::MAX_DATA + 4;

impl Msg {
    const EMPTY: Msg = Msg { buf: [0; MSG_MAX], len: 0 };

    fn new(op: u16, args: &[u8]) -> Msg {
        let padded = (args.len() + 3) & !3;
        let mut m = Msg::EMPTY;
        m.buf[0..4].copy_from_slice(&N2H_SYNC.to_le_bytes());
        m.buf[4..6].copy_from_slice(&op.to_le_bytes());
        m.buf[6..8].copy_from_slice(&((8 + padded) as u16).to_le_bytes());
        // TxPoolCnt, DevStatus (bit 0: WLAN connected), MinMaxPayload,
        // SocketTXFailure, SocketNonBlocking.
        m.buf[8] = TX_POOL;
        m.buf[16..16 + args.len()].copy_from_slice(args);
        m.len = 16 + padded;
        m
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn opcode(&self) -> u16 {
        u16::from_le_bytes([self.buf[4], self.buf[5]])
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Rx {
    /// Between commands: watching for a sync or CNYS.
    Hunt,
    /// After the command sync: the opcode and length, `n` bytes so far.
    Header(u8),
    /// The descriptor and payload: `left` bytes to come.
    Body { op: u16, left: u16 },
}

/// Counters for the run's report.
#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct NwpStats {
    pub boots: u32,
    pub commands: u32,
    pub messages: u32,
    pub edges: u32,
    pub version_reads: u32,
    pub stops: u32,
    pub bytes: u64,
    /// When the last command arrived (guest ns).
    pub last_command_ns: u64,
    pub connects: u32,
    pub sockets: u32,
    pub binds: u32,
    pub selects: u32,
    pub sends: u32,
    pub sends_dropped: u32,
    pub received: u32,
    pub received_dropped: u32,
    pub loopback: u32,
}

/// The first opcodes each way, for the report: (guest ms, opcode); a
/// command has bit 15 set.
pub const LOG: usize = 160;
/// The latest opcodes, for a picture of the traffic's timing.
pub const RECENT: usize = 48;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Nwp {
    nhib: bool,
    nreset: bool,
    /// Booted (or booting): nHIB and reset both high since an edge.
    on: bool,
    boot_at: Option<u64>,

    window: u32,
    rx: Rx,
    desc: [u8; BODY_MAX],
    desc_len: usize,

    queue: [Msg; QUEUE],
    q_head: usize,
    q_len: usize,
    cur: Msg,
    pos: usize,
    /// The host has sent CNYS and is reading `cur`.
    reading: bool,
    read_started: u64,

    irq: bool,
    irq_at: Option<u64>,

    pub net: sock::Net, #[cfg(feature = "wifi-radio")] radio: radio::Radio,

    pub stats: NwpStats,
    pub log: [(u32, u16); LOG],
    pub log_n: usize,
    recent: [(u32, u16); RECENT],
    recent_n: usize,
    /// Firmware, PHY and NWP versions the version query reports: the
    /// constants below unless the release says otherwise (`set_versions`).
    versions: [u8; 12],
}

impl Default for Nwp {
    fn default() -> Self {
        Self::new()
    }
}

impl Nwp {
    /// Report these firmware, PHY and NWP versions (four bytes each, in
    /// SimpleLink order) from now on: the ones the running release's main
    /// program was built against, as the module the update flashed would.
    /// Releases up to 1.12 want older ones than the defaults here, and put
    /// up "WLAN firmware is wrong version" over the operate screen without.
    pub fn set_versions(&mut self, versions: [u8; 12]) {
        self.versions = versions;
    }

    /// Pins as `Gpio` starts them: released, high. Nothing boots until
    /// nHIB or reset has been seen low and then high.
    pub const fn new() -> Nwp {
        Nwp {
            nhib: true,
            nreset: true,
            on: false,
            boot_at: None,
            window: 0,
            rx: Rx::Hunt,
            desc: [0; BODY_MAX],
            desc_len: 0,
            queue: [Msg::EMPTY; QUEUE],
            q_head: 0,
            q_len: 0,
            cur: Msg::EMPTY,
            pos: 0,
            reading: false,
            read_started: 0,
            irq: false,
            irq_at: None,
            net: sock::Net::new(), #[cfg(feature = "wifi-radio")] radio: radio::Radio::new(),
            stats: NwpStats {
                boots: 0,
                commands: 0,
                messages: 0,
                edges: 0,
                version_reads: 0,
                stops: 0,
                bytes: 0,
                last_command_ns: 0,
                connects: 0,
                sockets: 0,
                binds: 0,
                selects: 0,
                sends: 0,
                sends_dropped: 0,
                received: 0,
                received_dropped: 0,
                loopback: 0,
            },
            log: [(0, 0); LOG],
            log_n: 0,
            recent: [(0, 0); RECENT],
            recent_n: 0,
            versions: [
                FW_VERSION[0], FW_VERSION[1], FW_VERSION[2], FW_VERSION[3],
                PHY_VERSION[0], PHY_VERSION[1], PHY_VERSION[2], PHY_VERSION[3],
                NWP_VERSION[0], NWP_VERSION[1], NWP_VERSION[2], NWP_VERSION[3],
            ],
        }
    }

    /// WI_IRQ (P2_5, GIC 445).
    pub fn irq(&self) -> bool {
        self.irq
    }

    /// Whether the module is out of hibernate and reset.
    pub fn running(&self) -> bool {
        self.on
    }

    /// The CPU's pins: nHIB (P2_1) and nRESET (P2_4). The supply (P2_0) is
    /// not needed: the firmware never runs the module without it, and
    /// reset falls before the supply does.
    pub fn pins(&mut self, now_ns: u64, nhib: bool, nreset: bool) {
        let was = self.nhib && self.nreset;
        self.nhib = nhib;
        self.nreset = nreset;
        let is = nhib && nreset;
        if is && !was {
            self.power_off();
            self.on = true;
            self.boot_at = Some(now_ns + BOOT_NS);
            self.stats.boots += 1;
        } else if !is && was {
            self.power_off();
        }
    }

    fn power_off(&mut self) {
        self.on = false;
        self.boot_at = None;
        self.rx = Rx::Hunt;
        self.window = 0;
        self.q_len = 0;
        self.cur = Msg::EMPTY;
        self.pos = 0;
        self.reading = false;
        self.irq = false;
        self.irq_at = None;
        self.net.power_off(); #[cfg(feature = "wifi-radio")] self.radio.stop();
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        // A message read only in part holds the next one back until the
        // limit, which must then be an event of its own.
        let stalled = self.q_len > 0 && !self.irq && self.irq_at.is_none() && self.reading && self.pos < self.cur.len;
        let held = stalled.then_some(self.read_started + READ_LIMIT_NS);
        [self.boot_at, self.irq_at, held, self.net.select_deadline()].into_iter().flatten().min()
    }

    pub fn step(&mut self, now_ns: u64) {
        if self.boot_at.is_some_and(|t| now_ns >= t) {
            self.boot_at = None;
            let mut a = [0u8; 12];
            a[0..4].copy_from_slice(&self.net.start_status().to_le_bytes());
            self.send(Msg::new(OP_INIT_COMPLETE, &a));
            // A real NWP connects by itself with a stored profile and the
            // auto-connect policy.
            if self.net.start_status() == ROLE_AP || self.net.auto_connect() {
                self.connect();
            }
        }
        self.select_step(now_ns);
        if !self.irq && self.irq_at.is_some_and(|t| now_ns >= t) {
            self.irq_at = None;
            self.irq = true;
            self.stats.edges += 1;
        }
        self.arm(now_ns);
    }

    /// `cur` is still being read (for at most READ_LIMIT_NS).
    fn mid_read(&self, now_ns: u64) -> bool {
        self.reading && self.pos < self.cur.len && now_ns < self.read_started.saturating_add(READ_LIMIT_NS)
    }

    /// Schedule the next message's edge, if one waits and nothing is in
    /// the way.
    fn arm(&mut self, now_ns: u64) {
        if self.on && !self.irq && self.irq_at.is_none() && self.q_len > 0 && !self.mid_read(now_ns) {
            self.irq_at = Some(now_ns + TURN_NS);
        }
    }

    pub(crate) fn send(&mut self, m: Msg) {
        if self.q_len < QUEUE {
            self.queue[(self.q_head + self.q_len) % QUEUE] = m;
            self.q_len += 1;
        }
    }

    fn log(&mut self, now_ns: u64, op: u16) {
        if self.log_n < LOG && op < 0xf000 {
            self.log[self.log_n] = ((now_ns / 1_000_000) as u32, op);
            self.log_n += 1;
        }
        self.recent[self.recent_n % RECENT] = ((now_ns / 1_000) as u32, op);
        self.recent_n += 1;
    }

    /// The latest opcodes each way, oldest first: (guest us, opcode).
    pub fn recent(&self) -> impl Iterator<Item = (u32, u16)> + '_ {
        let n = self.recent_n.min(RECENT);
        (self.recent_n - n..self.recent_n).map(|k| self.recent[k % RECENT])
    }

    /// CNYS: the host reads the next message. A message it left unread is
    /// dropped (it never does).
    fn start_read(&mut self, now_ns: u64) {
        self.irq = false;
        self.reading = true;
        self.read_started = now_ns;
        self.pos = 0;
        if self.q_len > 0 {
            self.cur = self.queue[self.q_head];
            // DevStatus as it is now: bit 0, WLAN connected.
            self.cur.buf[9] = self.net.connected as u8;
            self.q_head = (self.q_head + 1) % QUEUE;
            self.q_len -= 1;
            self.stats.messages += 1;
            self.log(now_ns, self.cur.opcode());
        } else {
            self.cur = Msg::EMPTY;
        }
    }

    fn command(&mut self, now_ns: u64, op: u16) {
        self.stats.commands += 1;
        self.stats.last_command_ns = now_ns;
        self.log(now_ns, op); #[cfg(feature = "wifi-radio")] if self.radio_command(op) { self.arm(now_ns); return; }
        let d = &self.desc[..self.desc_len.min(32)];
        let rsp = op & 0x7fff;
        match op {
            OP_DEVICE_GET => {
                // Status, DeviceSetId, Option, ConfigLen (u16 each).
                let field = |i: usize| u16::from_le_bytes([d.get(i).copied().unwrap_or(0), d.get(i + 1).copied().unwrap_or(0)]);
                let (set, opt) = (field(2), field(4));
                let mut a = [0u8; 28];
                a[2..4].copy_from_slice(&set.to_le_bytes());
                a[4..6].copy_from_slice(&opt.to_le_bytes());
                if set == DEVICE_GENERAL && opt == DEVICE_GENERAL_VERSION {
                    self.stats.version_reads += 1;
                    a[6..8].copy_from_slice(&20u16.to_le_bytes());
                    // SlDeviceVersion_t: ChipId (not checked; 0), then the
                    // three versions, RomVersion and padding 0.
                    a[12..24].copy_from_slice(&self.versions);
                    self.send(Msg::new(rsp, &a));
                } else {
                    self.send(Msg::new(rsp, &a[..8]));
                }
            }
            OP_STOP => {
                self.stats.stops += 1;
                self.send(Msg::new(rsp, &[0; 4]));
                self.send(Msg::new(OP_STOP_EVENT, &[0; 4]));
            }
            _ if self.socket_command(now_ns, op) => {}
            _ if self.wlan_command(op) => {}
            _ => {
                let n = response_desc(op) as usize;
                if n > 0 {
                    self.send(Msg::new(rsp, &[0; 32][..n]));
                }
            }
        }
        self.arm(now_ns);
    }

    /// One byte each way. The byte out comes from the message being read;
    /// the byte in is parsed whatever the host meant by it (a read clocks
    /// 0xFF, which never forms a sync).
    pub fn byte(&mut self, now_ns: u64, mosi: u8) -> u8 {
        self.stats.bytes += 1;
        if !self.on {
            return 0;
        }
        let miso = if self.reading && self.pos < self.cur.len {
            let b = self.cur.buf[self.pos];
            self.pos += 1;
            b
        } else {
            0
        };
        match self.rx {
            Rx::Hunt => {
                self.window = self.window >> 8 | (mosi as u32) << 24;
                if self.window == H2N_SYNC {
                    self.rx = Rx::Header(0);
                    self.reading = false;
                    self.window = 0;
                } else if self.window == CNYS {
                    self.window = 0;
                    self.start_read(now_ns);
                }
            }
            Rx::Header(n) => {
                self.desc[n as usize] = mosi;
                if n == 3 {
                    let op = u16::from_le_bytes([self.desc[0], self.desc[1]]);
                    let left = u16::from_le_bytes([self.desc[2], self.desc[3]]);
                    self.desc_len = 0;
                    if left == 0 {
                        self.rx = Rx::Hunt;
                        self.command(now_ns, op);
                    } else {
                        self.rx = Rx::Body { op, left };
                    }
                } else {
                    self.rx = Rx::Header(n + 1);
                }
            }
            Rx::Body { op, left } => {
                if self.desc_len < self.desc.len() {
                    self.desc[self.desc_len] = mosi;
                    self.desc_len += 1;
                }
                if left == 1 {
                    self.rx = Rx::Hunt;
                    self.command(now_ns, op);
                } else {
                    self.rx = Rx::Body { op, left: left - 1 };
                }
            }
        }
        if self.reading && self.pos == self.cur.len {
            self.arm(now_ns);
        }
        miso
    }
}

impl rza1::spi::SpiTarget for Nwp {
    fn select(&mut self, _now_ns: u64, _ssl: u8) {}
    fn deselect(&mut self, _now_ns: u64) {}
    fn transfer(&mut self, now_ns: u64, mosi: u8) -> u8 {
        self.byte(now_ns, mosi)
    }
}

mod sock;
pub(crate) mod rx_only;
pub use sock::Lan;

#[cfg(test)]
mod tests;
#[cfg(feature = "wifi-radio")]
mod radio;
