//! The radio's RS-BA1 endpoint on core 3. Protocol: the socket-free rsba1
//! crate, derived from kappanhang (MIT; LICENSES/kappanhang-MIT.txt).
//! The byte bus remains links::CIV and core 0's existing Stream/deck mux.
//! Only this feature replaces the raw TCP service's link with TCP below.
use crate::links::{CIV, Link};
use rsba1::{CONTROL, Config, MAX_CIV, Peer, SERIAL, AUDIO, AUDIO_SAMPLES, Server};
use smoltcp::iface::{SocketHandle, SocketSet};
use smoltcp::socket::udp;
use smoltcp::wire::{IpAddress, IpEndpoint, Ipv4Address};
pub use rsba1::Radio;

static RADIO: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);
/// Core 0 selects its board before starting core 3. Login replacement must
/// never change this identity. The default preserves the IC-7300 endpoint.
pub fn select_radio(radio: Radio) {
    RADIO.store(u8::from(radio == Radio::Ic7610), core::sync::atomic::Ordering::Release);
}

pub static AUDIO_RX: hv_core::pcm::Ring<8192> = hv_core::pcm::Ring::new();

pub static TCP: Link<2048, 4096> = Link::new();
pub const SOCKETS: usize = 3;

pub const SID: u32 = 0x4948_c351;
static REVISION: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
// Only core 3 reads or writes this; settings and the UDP loop run in turn.
static mut CHANGED: Option<Config> = None;

fn credentials() -> Option<Config> {
    Config::new(
        option_env!("ICOM_HV_RSBA1_USER")?,
        option_env!("ICOM_HV_RSBA1_PASSWORD")?,
        SID,
    )
}

/// Keep the bridge attached even before a login has been configured.
pub fn tcp_link() -> &'static Link<2048, 4096> { &TCP }
const META: usize = 24;
const BYTES: usize = 8192;

// Each socket is lent its storage just once by core 3. Metadata is
// initialized at runtime so the empty entries do not occupy the image.
static mut DATA: [[[[u8; BYTES]; 2]; SOCKETS]; 3] = [[[[0; BYTES]; 2]; SOCKETS]; 3];
static mut METADATA: core::mem::MaybeUninit<[[[[udp::PacketMetadata; META]; 2]; SOCKETS]; 3]> =
    core::mem::MaybeUninit::uninit();
static CLAIMED: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static CONFIGURED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static mut SERVER: core::mem::MaybeUninit<Server> = core::mem::MaybeUninit::uninit();

pub struct Lan<'a> {
    pub server: &'a mut Server,
    handles: [[Option<SocketHandle>; SOCKETS]; 3],
    bus: &'a Link<2048, 4096>,
    tcp: &'a Link<2048, 4096>,
    tcp_frame: [u8; MAX_CIV],
    tcp_len: usize,
    tcp_since: u64,
    tcp_seen: u32,
    turn: usize,
    revision: u32,
    role_mask: u8,
}

impl Lan<'static> {
    pub fn configured(sockets: &mut SocketSet<'_>) -> Option<Self> {
        if CONFIGURED.swap(true, core::sync::atomic::Ordering::Relaxed) { return None; }
        #[cfg(all(feature = "pi400", target_arch = "aarch64"))]
        let saved = super::core3::genet3::card().and_then(crate::radios::load_rsba1).ok().flatten();
        #[cfg(not(all(feature = "pi400", target_arch = "aarch64")))]
        let saved: Option<Config> = None;
        let config = saved.or_else(credentials).unwrap_or(Config::disabled(SID));
        // This module is initialized once, by the one networking core.
        let radio = if RADIO.load(core::sync::atomic::Ordering::Acquire) == 1 { Radio::Ic7610 } else { Radio::Ic7300 };
        let server = unsafe { &mut *(&raw mut SERVER) }.write(Server::with_radio(config, radio));
        let mut lan = Self::new(server, &CIV, &TCP);
        lan.add_interface(sockets, 0);
        Some(lan)
    }
    fn socket(i: usize, k: usize) -> Option<udp::Socket<'static>> {
        assert!(i<3 && k<SOCKETS);
        let bit = 1 << (i*SOCKETS+k);
        if CLAIMED.fetch_or(bit,core::sync::atomic::Ordering::Relaxed) & bit != 0 { return None; }
        // Initialize the uninitialized storage before making typed refs.
        let m = unsafe {
            let p = core::ptr::addr_of_mut!((*(*(&raw mut METADATA)).as_mut_ptr())[i][k]);
            p.write([[udp::PacketMetadata::EMPTY; META];2]);
            &mut *p
        };
        let d = unsafe { &mut (*(&raw mut DATA))[i][k] };
        let ([mr, mt], [dr, dt]) = (m, d);
        Some(udp::Socket::new(
            udp::PacketBuffer::new(&mut mr[..], &mut dr[..]),
            udp::PacketBuffer::new(&mut mt[..], &mut dt[..]),
        ))
    }
    pub fn add_interface(&mut self, sockets: &mut SocketSet<'_>, i: usize) {
        for (k, port) in [CONTROL, SERIAL, AUDIO].into_iter().enumerate() {
            let Some(mut s) = Self::socket(i, k) else { continue };
            // Fresh sockets have fixed, distinct ports; they are not bound
            // elsewhere: guest-udp and this service are different radios.
            if s.bind(port).is_ok() {
                self.handles[i][k] = Some(sockets.add(s));
            }
        }
    }
}

impl<'a> Lan<'a> {
    /// Exposed for host tests: the same byte bridge as the smoltcp loop.
    pub fn new(
        server: &'a mut Server,
        bus: &'a Link<2048, 4096>,
        tcp: &'a Link<2048, 4096>,
    ) -> Self {
        bus.connected();
        Self {
            server,
            handles: [[None; SOCKETS]; 3],
            bus,
            tcp,
            tcp_frame: [0; MAX_CIV],
            tcp_len: 0,
            tcp_since: 0,
            tcp_seen: 0,
            turn: 0,
            revision: 0,
            role_mask: 0,
        }
    }
    /// Run before NIC polling so a debug-only interface never accepts RS-BA1.
    pub fn prepare<'b>(&mut self, eth: &mut SocketSet<'b>, wifi: Option<&mut SocketSet<'b>>, usb: Option<&mut SocketSet<'b>>, policy: crate::roles::Policy) {
        let mut sets = [Some(eth), wifi, usb];
        let mask = sets.iter().enumerate().fold(0, |mask, (i, set)| {
            mask | if set.is_some() && policy.role(i).radio() { 1 << i } else { 0 }
        });
        if mask != self.role_mask {
            self.server.disconnect();
            AUDIO_RX.skip(AUDIO_RX.len());
            self.role_mask = mask;
        }
        for (i, set) in sets.iter_mut().enumerate() {
            let Some(set) = set else { continue };
            for (k, port) in [CONTROL, SERIAL, AUDIO].into_iter().enumerate() {
                let Some(h) = self.handles[i][k] else { continue };
                let s = set.get_mut::<udp::Socket>(h);
                if mask & (1 << i) == 0 { s.close(); }
                else if !s.is_open() { let _ = s.bind(port); }
            }
        }
    }
    /// Copy radio bytes to both clients; then put complete client frames
    /// onto the one bus before core 0's existing deck mux. A TCP fragment
    /// waits for its own terminator, so it cannot swallow an RS-BA1 frame.
    pub fn bridge(&mut self, now: u64) {
        let mut b = [0; MAX_CIV];
        // The two consumers apply backpressure to the common byte stream.
        // With no TCP listener there is no need to retain its copy.
        let room = if self.tcp.is_connected() {
            self.tcp.from_radio.free()
        } else {
            b.len()
        };
        let n = self
            .bus
            .from_radio
            .pop(&mut b[..room.min(MAX_CIV).min(self.server.civ_room())]);
        if self.tcp.is_connected() {
            self.tcp.from_radio.push(&b[..n]);
        }
        self.server.write_civ(&b[..n]);
        self.server.poll(now);

        let change = self.tcp.change(&mut self.tcp_seen);
        if change.gone || change.came {
            self.tcp_len = 0;
        }
        if self.tcp_len > 0 && now.saturating_sub(self.tcp_since) >= 100 {
            self.tcp_len = 0; // an incomplete TCP command cannot hold RS-BA1
        }
        // A full frame goes in one push. ByteRing has one producer here
        // and one consumer on core 0, so the free-space check is stable.
        if self.bus.to_radio.free() < MAX_CIV {
            return;
        }
        for offset in 0..2 {
            let source = (self.turn + offset) % 2;
            let n = if source == 0 {
                while self.tcp_len < MAX_CIV {
                    let mut byte = [0];
                    if self.tcp.to_radio.pop(&mut byte) == 0 {
                        break;
                    }
                    if self.tcp_len == 0 {
                        self.tcp_since = now;
                    }
                    self.tcp_frame[self.tcp_len] = byte[0];
                    self.tcp_len += 1;
                    if byte[0] == 0xfd || byte[0] == 0xfc {
                        break;
                    }
                }
                if self.tcp_len == 0 {
                    0
                } else if matches!(self.tcp_frame[self.tcp_len - 1], 0xfd | 0xfc)
                    || self.tcp_len == MAX_CIV
                {
                    let n = self.tcp_len;
                    b[..n].copy_from_slice(&self.tcp_frame[..n]);
                    self.tcp_len = 0;
                    n
                } else {
                    0
                }
            } else {
                self.server.read_civ(&mut b)
            };
            if n > 0 {
                self.bus.to_radio.push(&b[..n]);
                self.turn = 1 - source;
                break;
            }
        }
    }
    /// Core 3 alone consumes the PCM ring. Drop old/inactive audio and
    /// pad underruns with silence, preserving the negotiated packet cadence.
    pub fn audio<const N: usize>(&mut self, now: u64, ring: &hv_core::pcm::Ring<N>) {
        let _perf = hv_core::perf::Scope::new(hv_core::perf::AUDIO);
        if !self.server.audio_open() {
            ring.skip(ring.len());
            return;
        }
        if self.server.audio_due(now) {
            if ring.len() > AUDIO_SAMPLES * 2 { ring.skip(ring.len() - AUDIO_SAMPLES); }
            let mut pcm = [0; AUDIO_SAMPLES];
            ring.pop(&mut pcm);
            self.server.write_audio(now, &pcm);
        }
    }
    pub fn step<'b>(
        &mut self,
        now: u64,
        eth: &mut SocketSet<'b>,
        wifi: Option<&mut SocketSet<'b>>,
        usb: Option<&mut SocketSet<'b>>,
    ) {
        let revision = REVISION.load(core::sync::atomic::Ordering::Relaxed);
        if revision != self.revision {
            if let Some(config) = unsafe { *(&raw const CHANGED) } { self.server.configure(config); }
            AUDIO_RX.skip(AUDIO_RX.len());
            self.revision = revision;
        }
        let mut sets = [Some(eth), wifi, usb];
        let mut b = [0; rsba1::MAX_DATAGRAM];
        for (i, set) in sets.iter_mut().enumerate() {
            let Some(set) = set else {
                continue;
            };
            for (k, port) in [CONTROL, SERIAL, AUDIO].into_iter().enumerate() {
                let Some(h) = self.handles[i][k] else {
                    continue;
                };
                // One burst per pass, bounded like the firmware's queue.
                for _ in 0..META {
                    let s = set.get_mut::<udp::Socket>(h);
                    let Ok((n, meta)) = s.recv_slice(&mut b) else {
                        break;
                    };
                    let IpAddress::Ipv4(address) = meta.endpoint.addr;
                    if !crate::access::native_allowed(address.octets()){continue;}
                    self.server.receive(
                        now,
                        port,
                        Peer {
                            address: address.octets(),
                            port: meta.endpoint.port,
                            interface: i as u8,
                        },
                        &b[..n],
                    );
                }
            }
        }
        self.bridge(now);
        self.audio(now, &AUDIO_RX);
        while let Some(d) = self.server.datagram() {
            let i = d.peer.interface as usize;
            let k = match d.port { CONTROL => 0, SERIAL => 1, _ => 2 };
            let Some(set) = sets.get_mut(i).and_then(Option::as_mut) else {
                continue;
            };
            let Some(h) = self.handles[i][k] else {
                continue;
            };
            let to = IpEndpoint::new(Ipv4Address::from(d.peer.address).into(), d.peer.port);
            // A full socket may drop a tracked packet: its copy stays in
            // the server's history for the client's retransmit request.
            let _ = set.get_mut::<udp::Socket>(h).send_slice(d.data(), to);
        }
    }
}

pub use crate::login::LoginRequest;
#[cfg(all(target_arch = "aarch64", feature = "pi400"))]
pub(crate) fn set_login(request: &LoginRequest) -> Result<(),&'static str> {
    request.finish(|user,password| {
        let config = crate::radios::save_rsba1(super::core3::genet3::card()?,user,password)?;
        unsafe { *(&raw mut CHANGED) = Some(config); }
        REVISION.fetch_add(1,core::sync::atomic::Ordering::Relaxed);
        Ok(())
    })
}

#[cfg(all(target_arch = "aarch64", not(feature = "pi400")))]
pub(crate) fn set_login(_: &LoginRequest) -> Result<(),&'static str> {
    Err("no card of its own on this host")
}
