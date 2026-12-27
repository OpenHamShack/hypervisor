//! The two TCP services and the rings that join them to the radio.
//!
//! Each service is one TCP port taking one client at a time, and a pair of
//! single-producer single-consumer byte rings (`hv_core::bytering`): the
//! network core produces into `to_radio` and consumes `from_radio`, the
//! guest's core the other way round. Neither side ever waits on the other:
//! core 0 moves bytes only when it is at EL2 anyway (a timer event, or a
//! trap), never by polling, and a full ring simply stops the TCP window,
//! which is what backpressure should be.
//!
//! A client connecting or leaving is told to core 0 through `session`, a
//! counter bumped on each (odd while a client is connected): the radio's
//! models reset their parsers and say hello on a connect (rf.c sends its
//! "scope" line), and the live receiver falls back to its synthetic
//! signals on a disconnect. `start` marks where the new client's bytes
//! begin in `to_radio`, so nothing of the last client's stream is parsed
//! as the start of the next.
//!
//! **Ports** (one each, raw TCP by default; card-backed Access token mode
//! requires `auth TOKEN\n` on write-capable ports; see notes/security.md):
//! - `CIV_PORT` 7300: raw CI-V bytes to and from SCIF0, the radio's CI-V
//!   port (the REMOTE jack's single-wire bus, echo included). This is the
//!   socket civ_hub.py takes in QEMU's place; anything that speaks CI-V
//!   over TCP (hamlib's `-r HOST:7300`) can use it directly, one at a time.
//! - `RF_PORT` 7301: rf.c's framing for the live receiver (radios/ic7300's
//!   `rf` module): "RF" frames in, text lines ("scope", "status") out. This
//!   is the socket rf_bridge.py takes in QEMU's place.
//! - `FP_PORT` 7302: the front-panel control protocol (parts::fpctl), text
//!   lines in and one reply line out per command, as icom-emu's control
//!   socket speaks it: fp.py, webpanel.py and the Mac app's panel client
//!   run against the Pi unchanged. Core 0 runs the lines through its own
//!   Fpctl, as it does the 3D radio's pointer gestures.
//! - `POINTER_PORT` 7303: a remote pointer, `pointer X Y [down|up|wheel
//!   N]` lines in display pixels (input::share::pointer_line), no replies.
//!   Core 3 applies them to input::share::POINTER itself, the word a USB
//!   mouse's driver would publish, so the renderer picks and gestures them
//!   as a mouse: a click on the 3D model works from anywhere.
//! - `GDB_PORT` 7304 (with the `gdb` feature): GDB's remote serial
//!   protocol for the guest (hv's gdb.rs). Core 3 moves bytes only and
//!   raises `GDB_ATTN`; core 0 does the framing and the commands, at a
//!   guest exit, because only it can touch the guest's registers.
//! - `FT8TAP_PORT` 7306 (with the `ft8tap` feature; 7305 is
//!   `pi400_netboot.py`'s control port, notes/pi400.md): a one-way
//!   stream, raw s16le mono at 48 kHz, of SSIF0 RX L (DX_REC L, the
//!   received audio before AF gain) as the radio's own CPU reads it -
//!   the proof step for an FT8 decoder in firmware (notes/ft8.md). No
//!   framing, no replies: connect and read. `FT8TAP` is the cross-core
//!   ring the radio's DSP model (core 0) pushes into and this service
//!   drains, the same `hv_core::pcm::Ring` the HDMI speaker uses, so
//!   core 3 reads it with no help from core 0's netlink byte-mover.

//! - `AUDIO_PORT` 7308: framed 48 kHz s16le speaker PCM, receive only.
//!   See notes/speaker-audio.md; one client across all interfaces.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use hv_core::bytering::ByteRing;

/// Receive-only framed speaker PCM on every interface; one client total.
pub const AUDIO_PORT: u16 = 7308;
pub static AUDIO: crate::audio::AudioRing<8> = crate::audio::AudioRing::new();

/// CP2102 connector: IC-7300 SCIF1 / IC-7610 SCIF6, or linked REMOTE bus.
/// guest-ohs uses the same bounded raw service for IC-9700 SCIF0 text.
/// 7307 stays IC-705 USB(B); 7308 stays receive speaker audio.
pub const USB_CIV_PORT: u16 = 7309;
/// IC-9700 [DATA] SCIF5. Ingress is receive-safe CI-V only (DATA=CI-V).
#[cfg(feature = "serial9700")]
pub const DATA_CIV_PORT: u16 = 7310;
#[cfg(feature = "serial9700")]
pub static DATA_CIV: Link<2048, 4096> = Link::new();
#[cfg(feature = "serial7300")]
pub static USB_CIV: Link<2048, 4096> = Link::new();

pub const CIV_PORT: u16 = 7300;
pub const RF_PORT: u16 = 7301;
pub const FP_PORT: u16 = 7302;
pub const POINTER_PORT: u16 = 7303;
pub const GDB_PORT: u16 = 7304;
#[cfg(feature = "ft8tap")]
pub const FT8TAP_PORT: u16 = 7306;

pub struct Link<const IN: usize, const OUT: usize> {
    /// Network to radio.
    pub to_radio: ByteRing<IN>,
    /// Radio to network.
    pub from_radio: ByteRing<OUT>,
    session: AtomicU32,
    start: AtomicU32,
    /// Bytes each way, for the reports.
    pub bytes_in: AtomicU32,
    pub bytes_out: AtomicU32,
    /// Clients served.
    pub clients: AtomicU32,
}

/// What core 0 has to do about the client since it last looked.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Change {
    /// The client it knew has gone (or been replaced).
    pub gone: bool,
    /// A client is connected now that it had not seen.
    pub came: bool,
}

impl<const IN: usize, const OUT: usize> Link<IN, OUT> {
    pub const fn new() -> Self {
        Link {
            to_radio: ByteRing::new(),
            from_radio: ByteRing::new(),
            session: AtomicU32::new(0),
            start: AtomicU32::new(0),
            bytes_in: AtomicU32::new(0),
            bytes_out: AtomicU32::new(0),
            clients: AtomicU32::new(0),
        }
    }

    /// Network side: a client has connected. Whatever the radio said to
    /// nobody is dropped first.
    pub fn connected(&self) {
        self.from_radio.clear();
        self.start.store(self.to_radio.mark(), Ordering::Relaxed);
        self.clients.fetch_add(1, Ordering::Relaxed);
        // Release: the mark is visible before the session that names it.
        self.session.fetch_add(1, Ordering::Release);
    }

    /// Network side: the client has gone.
    pub fn disconnected(&self) {
        self.session.fetch_add(1, Ordering::Release);
    }

    /// Whether a client is connected, as the network side last said.
    pub fn is_connected(&self) -> bool {
        self.session.load(Ordering::Acquire) & 1 == 1
    }

    /// Radio-side RF bytes only while the source owns a live session.
    /// Disconnect may leave queued bytes; the next connect's mark skips
    /// them. Feeding them after `off` would restart a stopped receiver.
    pub fn receive(&self, out: &mut [u8]) -> usize {
        if self.is_connected() { self.to_radio.pop(out) } else { 0 }
    }

    /// Radio side: what has changed since `seen` (the session it last
    /// saw, updated). On a new client, the bytes before its own are
    /// skipped.
    pub fn change(&self, seen: &mut u32) -> Change {
        let now = self.session.load(Ordering::Acquire);
        if now == *seen {
            return Change::default();
        }
        let c = Change { gone: *seen & 1 == 1, came: now & 1 == 1 };
        if c.came {
            self.to_radio.skip_to(self.start.load(Ordering::Relaxed));
        }
        *seen = now;
        c
    }
}

impl<const IN: usize, const OUT: usize> Default for Link<IN, OUT> {
    fn default() -> Self {
        Self::new()
    }
}

/// CI-V is slow (19200 baud at most is 2 KB/s): small rings.
pub static CIV: Link<2048, 4096> = Link::new();
/// The live receiver: audio (up to 96 KB/s of 48 kHz s16) and spectrum
/// in, a few text lines a second out. 64 KB in is over half a second.
pub static RF: Link<65536, 4096> = Link::new();
/// fpctl: command lines in, reply lines out; a `list` reply is the longest
/// at about 400 bytes.
pub static FP: Link<2048, 4096> = Link::new();

/// `ft8tap`: the DX_REC L samples, 16-bit, cross-core from the radio's
/// DSP model (core 0) to this service (core 3). 65,536 samples is 1.37 s
/// at 48 kHz - enough to ride out a TCP stall. `hv_core::pcm::Ring` never
/// reorders or skips ahead: a full ring drops the newest samples
/// (counted, `dropped()`), so a slow reader simply falls behind real
/// time rather than losing a slice out of the middle of the stream.
#[cfg(feature = "ft8tap")]
pub static FT8TAP: hv_core::pcm::Ring<65536> = hv_core::pcm::Ring::new();

/// GDB: packets in are small (the largest, a register or memory write, is
/// under 4 KB); out, a `monitor lcd` dump is a few hundred KB, which core
/// 0 sends while the guest is halted, waiting for room as it goes.
pub static GDB: Link<4096, 16384> = Link::new();
/// Set by core 3 whenever the GDB port has news (bytes in, a client come
/// or gone); cleared by core 0 when it looks. This one flag is all core 0
/// reads on its timer path while no debugger is busy, so a hypervisor
/// built with the debugger and none attached pays one load a timer event.
pub static GDB_ATTN: AtomicBool = AtomicBool::new(false);

/// The network's state, for the hypervisor's reports: the IPv4 address
/// DHCP gave (0 until then), and the adapter's link speed in Mb/s (0:
/// down or no adapter).
pub static ADDRESS: AtomicU32 = AtomicU32::new(0);
pub static LINK_MBPS: AtomicU32 = AtomicU32::new(0);
/// Ethernet frames each way, and the network core's loop passes per
/// second (how busy it is), for the reports.
pub static FRAMES_IN: AtomicU32 = AtomicU32::new(0);
pub static FRAMES_OUT: AtomicU32 = AtomicU32::new(0);
pub static LOOPS_PER_S: AtomicU32 = AtomicU32::new(0);

/// Work the hypervisor hands the network core: a function core 3 calls
/// once per loop pass, which must return quickly when it has nothing to
/// do. The radio's EEPROM saves to the SD card run here (hv's card.rs),
/// because the guest stops while core 0 is at EL2 and a save holds the
/// card for tens of milliseconds; core 3 only delays packets meanwhile.
static IDLE: AtomicUsize = AtomicUsize::new(0);

pub fn set_idle(f: fn()) {
    IDLE.store(f as usize, Ordering::Release);
}

pub fn run_idle() {
    let f = IDLE.load(Ordering::Acquire);
    if f != 0 {
        // Only ever stored from a `fn()` in set_idle.
        let f: fn() = unsafe { core::mem::transmute(f) };
        f();
    }
}

/// Core 0's health, for the network core's trial watch on the Pi 400
/// (cardinstall.rs): the generic counter's value when the radio's main
/// image started (0 before), and at core 0's last housekeeping tick (0
/// before the first). Plain stores on core 0, plain loads on core 3; the
/// counter is the same on every core.
pub static MAIN_AT: AtomicU64 = AtomicU64::new(0);
pub static TICK_AT: AtomicU64 = AtomicU64::new(0);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_radio_side_sees_each_client_come_and_go() {
        let l: Link<16, 16> = Link::new();
        let mut seen = 0;
        assert_eq!(l.change(&mut seen), Change::default());
        l.connected();
        assert_eq!(l.change(&mut seen), Change { gone: false, came: true });
        assert_eq!(l.change(&mut seen), Change::default());
        l.disconnected();
        assert_eq!(l.change(&mut seen), Change { gone: true, came: false });
        // Gone and back between two looks: both.
        l.connected();
        l.disconnected();
        l.connected();
        assert_eq!(l.change(&mut seen), Change { gone: false, came: true });
        l.disconnected();
        l.connected();
        assert_eq!(l.change(&mut seen), Change { gone: true, came: true });
    }

    #[test]
    fn a_new_client_starts_clean_both_ways() {
        let l: Link<16, 16> = Link::new();
        let mut seen = 0;
        l.connected();
        l.change(&mut seen);
        l.to_radio.push(b"half a fr");
        l.disconnected();
        l.from_radio.push(b"said to nobody");
        l.connected();
        l.to_radio.push(b"RF");
        assert!(l.from_radio.is_empty());
        assert_eq!(l.change(&mut seen), Change { gone: true, came: true });
        let mut out = [0u8; 16];
        assert_eq!(l.to_radio.pop(&mut out), 2);
        assert_eq!(&out[..2], b"RF");
    }
}

/// RF source arbitration, core 3 only. A new accepted source always starts
/// a fresh link session so a partial frame from its predecessor is skipped.
pub const RF_NONE: u32 = 0;
pub const RF_NETWORK: u32 = 1;
pub const RF_FILE: u32 = 2;
struct RfOwner {owner:AtomicU32}
impl RfOwner {
    const fn new()->Self {Self {owner:AtomicU32::new(RF_NONE)}}
    fn claim<const IN:usize,const OUT:usize>(&self,owner:u32,link:&Link<IN,OUT>)->u32 {
        let old=self.owner.swap(owner,Ordering::AcqRel);
        if link.is_connected() {link.disconnected();}link.connected();old
    }
    fn release<const IN:usize,const OUT:usize>(&self,owner:u32,link:&Link<IN,OUT>) {
        if self.owner.compare_exchange(owner,RF_NONE,Ordering::AcqRel,Ordering::Acquire).is_ok() && link.is_connected() {link.disconnected();}
    }
}
static RF_OWNER: RfOwner = RfOwner::new();
pub static IQ_HZ: AtomicU64 = AtomicU64::new(0);
pub static IQ_IC9700: AtomicBool = AtomicBool::new(false);
pub static IQ_IF_WIDTH: AtomicU32 = AtomicU32::new(0);
/// Atomic receive-only port-10 preamp/ATT observation and selected IF side.
pub static IQ_FRONTEND: AtomicU32 = AtomicU32::new(0);

/// One writer on the guest core, one reader on the I/Q core. A sequence
/// brackets the seven committed RX words so a retune cannot mix generations.
pub struct RxDspWords { sequence: AtomicU32, words: [AtomicU32; 7] }
pub static IQ_RX_DSP: RxDspWords = RxDspWords {
    sequence: AtomicU32::new(0), words: [const { AtomicU32::new(0) }; 7],
};
impl RxDspWords {
    pub fn publish(&self, c: parts::iq::ic9700::Controls) {
        self.sequence.fetch_add(1, Ordering::SeqCst);
        for (out, v) in self.words.iter().zip([c.passband, c.mode, c.enable, c.agc, c.nb, c.notch, c.nr]) {
            out.store(v, Ordering::SeqCst);
        }
        self.sequence.fetch_add(1, Ordering::SeqCst);
    }
    pub fn read(&self) -> Option<parts::iq::ic9700::Controls> {
        let before = self.sequence.load(Ordering::SeqCst);
        if before == 0 || before & 1 != 0 { return None; }
        let w = self.words.each_ref().map(|a| a.load(Ordering::SeqCst));
        if before != self.sequence.load(Ordering::SeqCst) { return None; }
        Some(parts::iq::ic9700::Controls { passband: w[0], mode: w[1], enable: w[2],
            agc: w[3], nb: w[4], notch: w[5], nr: w[6] })
    }
}
pub static IQ_IC7300: AtomicBool = AtomicBool::new(false);
pub static IQ_CW_PITCH: AtomicU32 = AtomicU32::new(700);
pub static IQ_MODE: AtomicU32 = AtomicU32::new(255);
// Signed offsets/calibration use two's-complement words. Only core 0
// publishes these; the core-3 source takes a bounded snapshot per block.
pub static IQ_SCOPE_OFFSET: AtomicU32 = AtomicU32::new(0);
pub static IQ_SCOPE_SPAN: AtomicU32 = AtomicU32::new(0);
pub static IQ_CALIBRATION: AtomicU32 = AtomicU32::new((-300i32) as u32);
pub fn rf_owner() -> u32 { RF_OWNER.owner.load(Ordering::Acquire) }
pub fn rf_claim(owner: u32) -> u32 {
    let old=RF_OWNER.claim(owner,&RF);
    #[cfg(all(target_arch="aarch64",feature="pi400"))]
    if old!=RF_NONE && old!=owner {
        bcm2711::uart::print_line(format_args!("iq: {} replaced {} (newer RF source wins)",if owner==RF_FILE {"file"} else {"network"},if old==RF_FILE {"file"} else {"network"}));
    }
    old
}
pub fn rf_release(owner: u32) {RF_OWNER.release(owner,&RF);}
#[cfg(test)]
mod rf_source_tests {
    use super::*;
    #[test]
    fn newer_source_wins_and_late_disconnect_cannot_stop_it() {
        let owner=RfOwner::new();let l:Link<128,16>=Link::new();let mut seen=0;
        assert_eq!(owner.claim(RF_NETWORK,&l),RF_NONE);l.change(&mut seen);l.to_radio.push(b"RF partial network");
        assert_eq!(owner.claim(RF_FILE,&l),RF_NETWORK);l.to_radio.push(b"RF file");
        assert_eq!(l.change(&mut seen),Change {gone:true,came:true});
        let mut b=[0;128];let n=l.to_radio.pop(&mut b);assert_eq!(&b[..n],b"RF file");
        owner.release(RF_NETWORK,&l);assert!(l.is_connected());
        l.to_radio.push(b"partial file");assert_eq!(owner.claim(RF_NETWORK,&l),RF_FILE);l.to_radio.push(b"RF new network");
        l.change(&mut seen);let n=l.to_radio.pop(&mut b);assert_eq!(&b[..n],b"RF new network");
        owner.release(RF_FILE,&l);assert!(l.is_connected());l.to_radio.push(b"queued before stop");
        owner.release(RF_NETWORK,&l);assert!(!l.is_connected());
        assert_eq!(l.receive(&mut b),0,"stop cannot feed old queued RF frames after off");
        l.change(&mut seen);owner.claim(RF_FILE,&l);l.to_radio.push(b"fresh file");l.change(&mut seen);
        let n=l.receive(&mut b);assert_eq!(&b[..n],b"fresh file");
    }
}
