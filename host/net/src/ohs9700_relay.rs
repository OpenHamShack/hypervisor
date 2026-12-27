//! TCP relay for OHS firmware's own network console (2323), RAM loader
//! (9701, `netload_protocol::PORT` - not 7301, an earlier guess this file
//! carried until corrected 7 Dec 2026) and skin port (9702, added 12 Dec
//! 2026 alongside the loader pair - same `Side`, same reconnect handling,
//! nothing skin-specific here since the relay only copies bytes), reached
//! through ether9700's virtual cable. RAM-only, test-only, like
//! `ram-try-rf`; built only with `ohs9700-relay`.
//!
//! ether9700's cable (`ic9700::lan::Cable`) relays UDP datagram *payloads*
//! only: it is a hand-rolled DHCP/ARP/DNS server plus a UDP NAT, not a raw
//! Ethernet bridge, so the guest's own TCP SERVER sockets (OHS's smoltcp-like
//! stack, listening on 2323 and 9701) are unreachable from a real TCP client
//! today. Terminating TCP needs a real TCP stack somewhere; rather than
//! hand-roll one, this gives the guest's network a second smoltcp `Interface`
//! entirely on core 3. It CONNECTs out to 192.0.2.2:2323 / :9701 once a real
//! client reaches the Pi's own listener on `CONSOLE_PORT` / `LOADER_PORT`
//! (the Pi's own side stays 17301, clear of `links::RF_PORT`, hv's own
//! `--test-rf-network` service, even though the guest's own port turned
//! out to be 9701, not 7301), and copies bytes both ways until either side
//! closes.
//!
//! This interface answers to Cable's own gateway identity
//! (`ic9700::lan::GATEWAY`/`CABLE_MAC`), not a distinct third address: a
//! first version tried 192.0.2.3, correctly sized (Ethernet's 60-byte
//! minimum) ARP requests and SYNs included, and drew no reply at all from
//! the guest, not even a RST (verified on the build host's Pi 4, 7 Dec 2026,
//! `frames tx N rx 0` held however long the connect waited). OHS's firmware
//! evidently answers neither ARP nor TCP from a peer it never DHCP'd with;
//! appearing as the gateway it already trusts needs no separate hand-off.
//!
//! Frames between this interface and the guest are whole Ethernet frames
//! (ARP included, so smoltcp resolves the guest's MAC itself exactly as it
//! would over real wire) carried as length-prefixed records through two
//! more byte rings, the same two-step push/pop convention as the existing
//! UDP relay's `hv_core::udpframe`. `ic9700::lan::is_relay_arp`/`is_relay_tcp`
//! classify the guest's egress frames; netlink_ether9700.rs feeds anything
//! addressed the other way back to the guest unmodified, in the same
//! bounded per-tick loop as the UDP relay.
#[cfg(target_arch = "aarch64")]
use bcm2711::uart::print_line;
#[cfg(not(target_arch = "aarch64"))]
fn print_line(_: core::fmt::Arguments<'_>) {}
use hv_core::bytering::ByteRing;
use ic9700::lan::{CABLE_MAC, GATEWAY, GUEST};
use smoltcp::iface::{Config, Context, Interface, SocketHandle, SocketSet, SocketStorage};
use smoltcp::phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken};
use smoltcp::socket::tcp;
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address};

/// Guest to this relay: whole Ethernet frames, 2-byte LE length prefix.
pub static FROM_GUEST: ByteRing<8192> = ByteRing::new();
/// This relay to guest: whole Ethernet frames, 2-byte LE length prefix.
pub static TO_GUEST: ByteRing<8192> = ByteRing::new();

const RELAY_IP: [u8; 4] = GATEWAY;
const RELAY_MAC: [u8; 6] = CABLE_MAC;
const GUEST_IP: [u8; 4] = GUEST;

/// The Pi's own listening ports for a real client (the build host).
pub const CONSOLE_PORT: u16 = 2323;
pub const LOADER_PORT: u16 = 17301;
pub const SKIN_PORT: u16 = 17302;
/// OHS's own ports behind them, on its guest-side stack. The loader is
/// `netload_protocol::PORT`, 9701 - not 7301, a guess this file carried
/// until the coordinator named the real one, 7 Dec 2026. The skin port,
/// 9702, is `ui-bulk` in OHS's own naming (tools/skin/push.py).
const GUEST_CONSOLE_PORT: u16 = 2323;
const GUEST_LOADER_PORT: u16 = 9701;
const GUEST_SKIN_PORT: u16 = 9702;

const FRAME_MAX: usize = 1536;
const BUF: usize = 4096;

fn push_frame<const N: usize>(ring: &ByteRing<N>, frame: &[u8]) {
    if frame.len() > FRAME_MAX {
        return;
    }
    let mut buf = [0u8; 2 + FRAME_MAX];
    buf[..2].copy_from_slice(&(frame.len() as u16).to_le_bytes());
    buf[2..2 + frame.len()].copy_from_slice(frame);
    let n = 2 + frame.len();
    if ring.free() < n {
        return;
    }
    ring.push(&buf[..n]);
}

/// At most one frame: a header, then its body, from the same push.
fn pop_frame<const N: usize>(ring: &ByteRing<N>, buf: &mut [u8]) -> Option<usize> {
    if ring.len() < 2 {
        return None;
    }
    let mut header = [0u8; 2];
    ring.pop(&mut header);
    let n = u16::from_le_bytes(header) as usize;
    if n > buf.len() || ring.pop(&mut buf[..n]) != n {
        return None;
    }
    Some(n)
}

/// Frames classified as ours from the guest, and frames this interface
/// handed the guest - diagnostic only, read by the one periodic report
/// line in `Side::step`, so a stuck socket shows whether anything is
/// moving at the frame level at all.
pub static RAW_RX_FRAMES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static RAW_TX_FRAMES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// How many of those `tx` frames `board.lan_feed` (rza1::ether::
/// receive_frame) actually took, by its own return value - distinct
/// from whether OHS ever answers one. If this never grows, the model's
/// own MAC/descriptor checks are refusing the frame before OHS's
/// firmware gets a say, and the stuck connection is an hv bug, not a
/// firmware one.
pub static RAW_FED_OK: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static RAW_FED_FAIL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `netlink_ether9700.rs`: `board.lan_feed`'s own return for one relay frame.
pub fn note_fed(ok: bool) {
    if ok {
        RAW_FED_OK.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    } else {
        RAW_FED_FAIL.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}

/// `Board::lan_rx_debug`'s own counters, mirrored so the one diagnostic
/// print (core 3) can read them: has the guest ever written RMCR or
/// EDRRR at all, how many times `receive_frame` cleared EDRRR itself
/// because RMCR's continuous-reception bit read 0, and RMCR's value as
/// of the last `lan_feed` call.
pub static RMCR_WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub static EDRRR_WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub static EDRRR_MODEL_CLEARED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub static RMCR_AT_LAST_FEED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// EDMR software-reset writes: the only other path that zeroes RMCR/
/// EDRRR without going through their own counted write handlers.
pub static EDMR_SWR_WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// EESR as it read right before the last SWR cleared it: whatever
/// condition the guest's own driver was reacting to.
pub static EESR_AT_LAST_SWR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `netlink_ether9700.rs`: a copy of `board.lan_rx_debug()`'s tuple.
pub fn note_regs(rmcr_writes: u64, edrrr_writes: u64, edrrr_model_cleared: u64, rmcr_at_last_feed: u32, edmr_swr_writes: u64, eesr_at_last_swr: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    RMCR_WRITES.store(rmcr_writes, Relaxed);
    EDRRR_WRITES.store(edrrr_writes, Relaxed);
    EDRRR_MODEL_CLEARED.store(edrrr_model_cleared, Relaxed);
    RMCR_AT_LAST_FEED.store(rmcr_at_last_feed, Relaxed);
    EDMR_SWR_WRITES.store(edmr_swr_writes, Relaxed);
    EESR_AT_LAST_SWR.store(eesr_at_last_swr, Relaxed);
}
// Core 0 publishes the entry state; core 3 samples it for diagnostics only.
// Every word is atomic: no cross-core Rust data race. A report may straddle
// two feeds; these observations are not used to make DMA decisions.
static RX_FEED: [core::sync::atomic::AtomicU32; 12] =
    [const { core::sync::atomic::AtomicU32::new(0) }; 12];
pub fn note_rx_feed(d: rza1::ether::RxDebug) {
    let rd = d.descriptor.unwrap_or([0; 3]);
    let values = [d.result as u32, d.edmr, d.ecmr, d.edrrr, d.rmcr,
        d.rpadir, d.rdlar, d.rdfar, rd[0], rd[1], rd[2], d.descriptor.is_some() as u32];
    for (a, v) in RX_FEED.iter().zip(values) {
        a.store(v, core::sync::atomic::Ordering::Relaxed);
    }
}
/// Does the guest ever trigger TX at all, and does this model's own
/// write-back (`run_tx`) ever complete it, or fail outright - OHS's
/// driver waits 1000 ms for TX completion before faulting, independent
/// of any EESR bit, so `EESR_AT_LAST_SWR` reading clean does not rule
/// this out.
pub static EDTRR_WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub static TX_WRITEBACK_ATTEMPTED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub static TX_WRITEBACK_FAILED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// `netlink_ether9700.rs`: a copy of `board.lan_tx_debug()`'s tuple.
pub fn note_tx(edtrr_writes: u64, tx_writeback_attempted: u64, tx_writeback_failed: u64) {
    use core::sync::atomic::Ordering::Relaxed;
    EDTRR_WRITES.store(edtrr_writes, Relaxed);
    TX_WRITEBACK_ATTEMPTED.store(tx_writeback_attempted, Relaxed);
    TX_WRITEBACK_FAILED.store(tx_writeback_failed, Relaxed);
}
/// The guest's own first read of (EDMR, EDRRR, EDTRR) after the most
/// recent SWR - reset()'s own wait condition, as the guest observes it.
pub static EDMR_FIRST_READ_AFTER_SWR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static EDRRR_FIRST_READ_AFTER_SWR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static EDTRR_FIRST_READ_AFTER_SWR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `netlink_ether9700.rs`: a copy of `board.lan_swr_readback_debug()`'s tuple.
pub fn note_swr_readback(edmr: u32, edrrr: u32, edtrr: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    EDMR_FIRST_READ_AFTER_SWR.store(edmr, Relaxed);
    EDRRR_FIRST_READ_AFTER_SWR.store(edrrr, Relaxed);
    EDTRR_FIRST_READ_AFTER_SWR.store(edtrr, Relaxed);
}

/// Every guest-egress frame, by shape - unconditional, not gated by any
/// port this cable or the relay actually wants (`ic9700::lan::classify`).
/// Settles whether the guest ever sends TCP at all, and from/to which
/// ports and address, separately from whether `is_relay_tcp` recognises
/// it - the coordinator's own suspicion (7 Dec 2026) that a reply is
/// being sent but mis-routed to Cable rather than never sent at all.
pub static ARP_SEEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static TCP_SEEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static UDP_SEEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static OTHER_SEEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static LAST_TCP_SRC_PORT: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);
pub static LAST_TCP_DST_PORT: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);
pub static LAST_TCP_DST_IP: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `netlink_ether9700.rs`: one guest-egress frame, unconditionally.
pub fn note_shape(shape: ic9700::lan::FrameShape) {
    use core::sync::atomic::Ordering::Relaxed;
    match shape {
        ic9700::lan::FrameShape::Arp => {
            ARP_SEEN.fetch_add(1, Relaxed);
        }
        ic9700::lan::FrameShape::Ipv4Tcp { src_port, dst_port, dst_ip } => {
            TCP_SEEN.fetch_add(1, Relaxed);
            LAST_TCP_SRC_PORT.store(src_port, Relaxed);
            LAST_TCP_DST_PORT.store(dst_port, Relaxed);
            LAST_TCP_DST_IP.store(u32::from_be_bytes(dst_ip), Relaxed);
        }
        ic9700::lan::FrameShape::Ipv4Udp => {
            UDP_SEEN.fetch_add(1, Relaxed);
        }
        ic9700::lan::FrameShape::Ipv4Other | ic9700::lan::FrameShape::Other => {
            OTHER_SEEN.fetch_add(1, Relaxed);
        }
    }
}
/// The first 42 bytes (a whole Ethernet + ARP header) of the last frame
/// classified as ours, for the one diagnostic print - a plain copy, no
/// I/O, so core 0's "no locks, I/O or prints here" still holds here.
static mut LAST_RX_SAMPLE: [u8; 42] = [0; 42];

/// `netlink_ether9700.rs`: a frame the guest sent that `ic9700::lan::
/// is_relay_frame` has already told it belongs here, not to `Cable`.
pub fn push_from_guest(frame: &[u8]) {
    push_frame(&FROM_GUEST, frame);
    RAW_RX_FRAMES.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    let n = frame.len().min(42);
    unsafe { (&mut *(&raw mut LAST_RX_SAMPLE))[..n].copy_from_slice(&frame[..n]) };
}
/// Core 3 only: a copy of the last classified frame's first bytes.
pub fn last_rx_sample() -> [u8; 42] {
    unsafe { *(&raw const LAST_RX_SAMPLE) }
}
/// `netlink_ether9700.rs`: the next complete frame to feed the guest, if
/// any, once a millisecond, bounded the same way as the UDP relay.
pub fn pop_to_guest(buf: &mut [u8]) -> Option<usize> {
    pop_frame(&TO_GUEST, buf)
}

struct RawNic {
    rx: [u8; FRAME_MAX],
}
struct Rx<'a>(&'a [u8]);
struct Tx;
impl RxToken for Rx<'_> {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(self.0)
    }
}
impl TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = [0u8; FRAME_MAX];
        let r = f(&mut frame[..len]);
        // Ethernet's 60-byte minimum, as Cable's own ARP/UDP replies already
        // pad to (lan.rs: `r[..60].fill(0)`, `n.max(60)`): smoltcp hands this
        // Device exactly the logical frame length, which an ARP request (42)
        // or a bare SYN (54) both fall under. `frame` is zero-initialized, so
        // padding is already zero; only the length sent needs to grow.
        push_frame(&TO_GUEST, &frame[..len.max(60)]);
        RAW_TX_FRAMES.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        r
    }
}
impl Device for RawNic {
    type RxToken<'a>
        = Rx<'a>
    where
        Self: 'a;
    type TxToken<'a>
        = Tx
    where
        Self: 'a;
    fn receive(&mut self, _now: Instant) -> Option<(Rx<'_>, Tx)> {
        let n = pop_frame(&FROM_GUEST, &mut self.rx)?;
        Some((Rx(&self.rx[..n]), Tx))
    }
    fn transmit(&mut self, _now: Instant) -> Option<Tx> {
        Some(Tx)
    }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default();
        c.max_transmission_unit = FRAME_MAX;
        c.medium = Medium::Ethernet;
        c
    }
}

static mut RELAY_SOCKETS: [SocketStorage; 3] = [SocketStorage::EMPTY; 3];
static mut CONSOLE_RX: [u8; BUF] = [0; BUF];
static mut CONSOLE_TX: [u8; BUF] = [0; BUF];
static mut LOADER_RX: [u8; BUF] = [0; BUF];
static mut LOADER_TX: [u8; BUF] = [0; BUF];
static mut SKIN_RX: [u8; BUF] = [0; BUF];
static mut SKIN_TX: [u8; BUF] = [0; BUF];

fn relay_socket(rx: &'static mut [u8], tx: &'static mut [u8]) -> tcp::Socket<'static> {
    let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
    s.set_nagle_enabled(false);
    // A guest that never answers (OHS not up, or its console off) must not
    // hold the local ephemeral port forever.
    s.set_timeout(Some(Duration::from_secs(30)));
    s
}

/// One side of one port pair: the Pi's real listener and the guest-facing
/// client socket that stands in for a real peer.
struct Side {
    name: &'static str,
    relay: SocketHandle,
    guest_port: u16,
    listen: SocketHandle,
    listen_port: u16,
    local_port: u16,
    /// Whether a `connect()` for the client now on `listen` has gone out.
    /// `SynSent`/`SynReceived` also fail `may_recv`/`may_send`, so without
    /// this a host client was closed the instant it arrived, mid-handshake,
    /// never given the chance the guest's own TCP server needs to answer.
    attempted: bool,
    /// The relay socket's state last reported, so a change (not every
    /// tick) becomes one `ohs-net:` serial line - the only visibility into
    /// whether the guest side ever answers, short of a board capture.
    reported: tcp::State,
}
impl Side {
    fn step(&mut self, cx: &mut Context, sockets: &mut SocketSet<'_>, main: &mut SocketSet<'_>) {
        let host = main.get_mut::<tcp::Socket>(self.listen);
        if host.state() == tcp::State::Closed {
            let _ = host.listen(self.listen_port);
        }
        let host_active = matches!(host.state(), tcp::State::Established | tcp::State::CloseWait);
        if !host_active {
            self.attempted = false;
        }
        let relay = sockets.get_mut::<tcp::Socket>(self.relay);
        if host_active && relay.state() == tcp::State::Closed && !self.attempted {
            self.local_port = if self.local_port >= 60000 { 40001 } else { self.local_port + 1 };
            self.attempted = relay.connect(cx, (Ipv4Address::from(GUEST_IP), self.guest_port), self.local_port).is_ok();
        }
        if !host_active && relay.state() != tcp::State::Closed {
            relay.abort();
        }
        // The real client's own FIN (host.may_recv() false, but host itself still
        // CloseWait, not yet closed) reaches the guest only if this side closes too:
        // nothing else here watches for it, so without this a client that closes
        // right after the banner - the reconnect check this relay exists for - would
        // wait out `relay`'s own 30 s idle timeout before the next SYN finds anything
        // listening, regardless of whether the guest itself ever answers promptly.
        // Mirrors OHS's own console.rs idiom (closing as soon as may_recv goes false)
        // rather than waiting for the far end to act first.
        if host_active && !host.may_recv() && relay.state() != tcp::State::Closed {
            relay.close();
        }
        let mut buf = [0u8; 1024];
        let host = main.get_mut::<tcp::Socket>(self.listen);
        let relay = sockets.get_mut::<tcp::Socket>(self.relay);
        while relay.may_send() && relay.can_send() && host.can_recv() {
            let Ok(n) = host.recv_slice(&mut buf) else { break };
            if n == 0 || relay.send_slice(&buf[..n]).is_err() {
                break;
            }
        }
        while host.may_send() && host.can_send() && relay.can_recv() {
            let Ok(n) = relay.recv_slice(&mut buf) else { break };
            if n == 0 || host.send_slice(&buf[..n]).is_err() {
                break;
            }
        }
        // TIME-WAIT has already received the guest's FIN. Keeping the host
        // in CLOSE-WAIT until that timer expires prevents its listener from
        // accepting the next banner probe. Drain any final bytes, then close
        // the host now; the next inactive-host step aborts the old relay tuple.
        // SynSent/SynReceived must still be allowed to finish their handshake.
        if host_active && self.attempted && !relay.can_recv()
            && matches!(relay.state(), tcp::State::Closed | tcp::State::TimeWait) {
            host.close();
        }
        if relay.state() != self.reported {
            use core::sync::atomic::Ordering::Relaxed;
            print_line(format_args!(
                "ohs-net: {} relay {:?} -> {:?} (guest tcp {}); frames tx {} fed-ok {} fed-fail {} rx {}; \
                 rmcr_writes {} edrrr_writes {} edrrr_model_cleared {} rmcr_at_last_feed {} edmr_swr_writes {} \
                 eesr_at_last_swr {:#010x}; edtrr_writes {} tx_writeback_attempted {} tx_writeback_failed {}; \
                 swr_readback edmr={:#010x} edrrr={:#010x} edtrr={:#010x}; \
                 shapes arp={} tcp={} udp={} other={}; last tcp src={} dst={} dst_ip={:08x}; last rx {:02x?}; \
                 rx_feed [result,edmr,ecmr,edrrr,rmcr,rpadir,rdlar,rdfar,rd0,rd1,buffer,readable]={:08x?}",
                self.name, self.reported, relay.state(), self.guest_port,
                RAW_TX_FRAMES.load(Relaxed),
                RAW_FED_OK.load(Relaxed),
                RAW_FED_FAIL.load(Relaxed),
                RAW_RX_FRAMES.load(Relaxed),
                RMCR_WRITES.load(Relaxed),
                EDRRR_WRITES.load(Relaxed),
                EDRRR_MODEL_CLEARED.load(Relaxed),
                RMCR_AT_LAST_FEED.load(Relaxed),
                EDMR_SWR_WRITES.load(Relaxed),
                EESR_AT_LAST_SWR.load(Relaxed),
                EDTRR_WRITES.load(Relaxed),
                TX_WRITEBACK_ATTEMPTED.load(Relaxed),
                TX_WRITEBACK_FAILED.load(Relaxed),
                EDMR_FIRST_READ_AFTER_SWR.load(Relaxed),
                EDRRR_FIRST_READ_AFTER_SWR.load(Relaxed),
                EDTRR_FIRST_READ_AFTER_SWR.load(Relaxed),
                ARP_SEEN.load(Relaxed),
                TCP_SEEN.load(Relaxed),
                UDP_SEEN.load(Relaxed),
                OTHER_SEEN.load(Relaxed),
                LAST_TCP_SRC_PORT.load(Relaxed),
                LAST_TCP_DST_PORT.load(Relaxed),
                LAST_TCP_DST_IP.load(Relaxed),
                last_rx_sample(),
                RX_FEED.each_ref().map(|v| v.load(Relaxed))
            ));
            self.reported = relay.state();
        }
    }
}

pub struct Relay {
    nic: RawNic,
    iface: Interface,
    sockets: SocketSet<'static>,
    console: Side,
    loader: Side,
    skin: Side,
}
impl Relay {
    /// `console_listen`/`loader_listen`/`skin_listen` are three more TCP
    /// sockets the caller has already added to its own, real-interface
    /// `SocketSet`, listening on `CONSOLE_PORT`/`LOADER_PORT`/`SKIN_PORT`.
    pub fn new(now_us: u64, seed: u64, console_listen: SocketHandle, loader_listen: SocketHandle, skin_listen: SocketHandle) -> Self {
        let mut nic = RawNic { rx: [0; FRAME_MAX] };
        let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(RELAY_MAC)));
        config.random_seed = seed;
        let mut iface = Interface::new(config, &mut nic, Instant::from_micros(now_us as i64));
        iface.update_ip_addrs(|a| {
            let _ = a.push(IpCidr::new(Ipv4Address::from(RELAY_IP).into(), 24));
        });
        let storage = unsafe { &mut *(&raw mut RELAY_SOCKETS) };
        let mut sockets = SocketSet::new(&mut storage[..]);
        let (crx, ctx) = unsafe { (&mut *(&raw mut CONSOLE_RX), &mut *(&raw mut CONSOLE_TX)) };
        let (lrx, ltx) = unsafe { (&mut *(&raw mut LOADER_RX), &mut *(&raw mut LOADER_TX)) };
        let (srx, stx) = unsafe { (&mut *(&raw mut SKIN_RX), &mut *(&raw mut SKIN_TX)) };
        let console = Side {
            name: "console",
            relay: sockets.add(relay_socket(crx, ctx)),
            guest_port: GUEST_CONSOLE_PORT,
            listen: console_listen,
            listen_port: CONSOLE_PORT,
            local_port: 40001,
            attempted: false,
            reported: tcp::State::Closed,
        };
        let loader = Side {
            name: "loader",
            relay: sockets.add(relay_socket(lrx, ltx)),
            guest_port: GUEST_LOADER_PORT,
            listen: loader_listen,
            listen_port: LOADER_PORT,
            local_port: 50001,
            attempted: false,
            reported: tcp::State::Closed,
        };
        let skin = Side {
            name: "skin",
            relay: sockets.add(relay_socket(srx, stx)),
            guest_port: GUEST_SKIN_PORT,
            listen: skin_listen,
            listen_port: SKIN_PORT,
            local_port: 55001,
            attempted: false,
            reported: tcp::State::Closed,
        };
        Self { nic, iface, sockets, console, loader, skin }
    }
    pub fn step(&mut self, now_us: u64, main: &mut SocketSet<'_>) {
        let now = Instant::from_micros(now_us as i64);
        self.iface.poll(now, &mut self.nic, &mut self.sockets);
        let cx = self.iface.context();
        self.console.step(cx, &mut self.sockets, main);
        self.loader.step(cx, &mut self.sockets, main);
        self.skin.step(cx, &mut self.sockets, main);
    }
}

/// Buffers for the Pi's own listening sockets, added by the caller to its
/// real interface's `SocketSet` (core3.rs, beside CI-V/RF/fpctl).
pub static mut HOST_CONSOLE_RX: [u8; BUF] = [0; BUF];
pub static mut HOST_CONSOLE_TX: [u8; BUF] = [0; BUF];
pub static mut HOST_LOADER_RX: [u8; BUF] = [0; BUF];
pub static mut HOST_LOADER_TX: [u8; BUF] = [0; BUF];
pub static mut HOST_SKIN_RX: [u8; BUF] = [0; BUF];
pub static mut HOST_SKIN_TX: [u8; BUF] = [0; BUF];
