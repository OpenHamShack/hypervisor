//! The host at the other end of a USB function's cable, standing in for a
//! PC with a CDC-ACM driver: as much of enumeration as a device needs to
//! see itself configured, then one serial port's bulk endpoints as a
//! plain byte stream (`tx` to the device, `rx` from it).
//!
//! It works from the device's own descriptors, so nothing here knows which
//! radio it is talking to: the first CDC data interface (class 0x0A) is the
//! port, its bulk OUT and IN endpoints the stream, and the communication
//! interface just before it the one that gets the class requests. Every
//! other IN endpoint (notifications, a second port) is read and dropped,
//! so the device never waits on a full buffer there.
//!
//! The sequence is what a Windows or Linux host does with a full-speed
//! device, cut to what a CDC-ACM device needs:
//!
//! 1. the D+ pull-up seen with VBUS present; 100 ms of attach debounce;
//!    a bus reset; 10 ms of reset recovery;
//! 2. GET_DESCRIPTOR(device, 64); SET_ADDRESS(1), which the controller
//!    answers by itself; GET_DESCRIPTOR(device, 18);
//!    GET_DESCRIPTOR(configuration, 9), then its whole length;
//! 3. SET_CONFIGURATION; SET_LINE_CODING (115200 8N1, which means nothing
//!    on USB); SET_CONTROL_LINE_STATE with both DTR and RTS inactive:
//!    either can be assigned to SEND/CW in the radio's USB settings.
//!
//! String descriptors are never asked for (no host needs them to open a
//! port).
//!
//! **One message at a time** (`paced`). A device whose answers are
//! fire-and-forget writes loses one produced while the last is still on
//! the wire: the IC-705's CI-V output calls its CDC write and ignores a
//! refusal (705E140 0x2002aa0c), so two commands in one packet, or a second
//! command before the first's answer has gone, cost the second answer. A
//! PC program talking CI-V sends a command and waits for its answer; paced,
//! the host does the same with the byte stream it is given: a packet ends
//! at the message's end byte, and the next message waits until an answer's
//! end byte has come back, then `PACE_GAP_NS` (a USB frame, so the device
//! has completed its write), or until `timeout` if no answer comes (a
//! command to another address, a broadcast).
//!
//! **Pacing.** The host makes at most one move a call to `step`, and asks
//! to be called again a little later after a move; when it is blocked (a
//! NAK, the driver has not cleared VALID or CTRT yet) it asks for nothing,
//! and the controller calls it again after the driver's next register
//! write (`Usb::update`). Between control-transfer stages it waits for
//! the driver to clear CTRT, so the driver sees every stage change on its
//! own, as the manual asks a driver to arrange (29.3.16 CTRT).

use super::{Ctl, Tok, HOST_LATENCY_NS};
use crate::fifo::Fifo;

/// Attach debounce (USB 2.0 7.1.7.3: at least 100 ms).
pub const ATTACH_NS: u64 = 100_000_000;
/// Reset recovery before the first request (10 ms).
pub const RECOVERY_NS: u64 = 10_000_000;
/// After SET_ADDRESS (2 ms, USB 2.0 9.2.6.3).
pub const SET_ADDRESS_NS: u64 = 2_000_000;
/// The device's own address once enumerated.
pub const ADDRESS: u8 = 1;
/// After a paced message's answer, before the next message.
pub const PACE_GAP_NS: u64 = 1_000_000;
pub const TX_BYTES: usize = 512;
pub const RX_BYTES: usize = 1024;
const DESC: usize = 512;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Phase {
    /// No pull-up seen (or no VBUS).
    Detached,
    /// The pull-up seen; the bus reset is due at this time.
    Debounce(u64),
    /// Enumerating: the request in `ENUM` order.
    Enum(u8),
    /// Configured; the port is open.
    Running,
    /// A descriptor request was stalled or made no sense: nothing more.
    Failed(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Stage {
    Setup,
    Data,
    /// The data stage is over: the status stage starts once CTRT is clear.
    StatusEnter,
    /// In the status stage: the handshake once CCPL is set.
    Status,
    /// Done: the completion is signalled once CTRT is clear.
    Finish,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Ctrl {
    req: [u8; 8],
    len: usize,
    data: [u8; DESC],
    done: usize,
    stage: Stage,
}

/// The requests, in order.
const GET_DEV64: u8 = 0;
const SET_ADDR: u8 = 1;
const GET_DEV18: u8 = 2;
const GET_CFG9: u8 = 3;
const GET_CFG: u8 = 4;
const SET_CFG: u8 = 5;
const LINE_CODING: u8 = 6;
const LINE_STATE: u8 = 7;
const ENUM_END: u8 = if cfg!(feature = "usb-cdc-aux") { 10 } else { 8 };

/// What happened, for a board's report.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Stats {
    pub resets: u32,
    pub transfers: u32,
    pub stalls: u32,
    pub configured_ns: Option<u64>,
    pub packets_out: u64,
    pub bytes_out: u64,
    pub packets_in: u64,
    pub bytes_in: u64,
    /// Bytes read from IN endpoints that are not the port's, and dropped.
    pub dropped_in: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct CdcHost {
    pub phase: Phase,
    xfer: Option<Ctrl>,
    total_cfg: usize,
    cfg_value: u8,
    pub ep_out: u8,
    pub ep_in: u8,
    pub comm_if: u16,
    /// To the device (the radio's CI-V input).
    pub tx: Fifo<TX_BYTES>,
    /// From the device.
    pub rx: Fifo<RX_BYTES>,
    pub stats: Stats,
    /// (end byte, how long to wait for an answer): `paced`.
    pace: Option<(u8, u64)>,
    /// A paced message is out: its answer is awaited until this time.
    awaiting: Option<u64>,
    /// No paced message before this time.
    next_ok: u64, #[cfg(feature = "usb-cdc-aux")] pub aux: Option<CdcPort>,
}

impl Default for CdcHost {
    fn default() -> Self {
        Self::new()
    }
}

impl CdcHost {
    pub const fn new() -> CdcHost {
        CdcHost {
            phase: Phase::Detached,
            xfer: None,
            total_cfg: 0,
            cfg_value: 1,
            ep_out: 0,
            ep_in: 0,
            comm_if: 0,
            tx: Fifo::new(),
            rx: Fifo::new(),
            stats: Stats { resets: 0, transfers: 0, stalls: 0, configured_ns: None, packets_out: 0, bytes_out: 0, packets_in: 0, bytes_in: 0, dropped_in: 0 },
            pace: None,
            awaiting: None,
            next_ok: 0, #[cfg(feature = "usb-cdc-aux")] aux: None,
        }
    }

    /// One message on the wire at a time: messages end with `end`, and
    /// each waits for an answer (a message from the device ending with
    /// `end`) or `timeout_ns` before the next goes.
    pub const fn paced(mut self, end: u8, timeout_ns: u64) -> CdcHost {
        self.pace = Some((end, timeout_ns));
        self
    }

    pub fn running(&self) -> bool {
        self.phase == Phase::Running
    }

    /// One move; the time to be called again, or None to wait for the
    /// driver's next register write.
    pub fn step(&mut self, c: &mut Ctl, now: u64) -> Option<u64> {
        let again = Some(now + HOST_LATENCY_NS);
        if !c.attached() {
            if self.phase != Phase::Detached { #[cfg(feature = "usb-hotplug")] self.disconnect();
                self.phase = Phase::Detached;
                self.xfer = None;
            }
            return None;
        }
        match self.phase {
            Phase::Detached => {
                self.phase = Phase::Debounce(now + ATTACH_NS);
                Some(now + ATTACH_NS)
            }
            Phase::Debounce(t) if now < t => Some(t),
            Phase::Debounce(_) => {
                c.bus_reset(now);
                self.stats.resets += 1;
                self.phase = Phase::Enum(GET_DEV64);
                Some(now + RECOVERY_NS)
            }
            Phase::Enum(SET_ADDR) => {
                // The controller answers it alone; the driver sees only
                // DVSQ move, so wait until it has taken the reset's DVST.
                if c.dvst_pending() || c.ctrt_pending() {
                    return None;
                }
                c.set_address(ADDRESS);
                self.phase = Phase::Enum(GET_DEV18);
                Some(now + SET_ADDRESS_NS)
            }
            Phase::Enum(ENUM_END) => {
                self.phase = Phase::Running;
                again
            }
            Phase::Enum(r) => { #[cfg(feature = "usb-cdc-aux")] if r == aux::LINE_CODING && !self.aux.as_ref().is_some_and(|p| p.ep_out != 0) { self.phase = Phase::Running; return again; } self.enumerate(c, r, now) },
            Phase::Running => self.run(c, now),
            Phase::Failed(_) => None,
        }
    }

    fn request(&self, r: u8) -> ([u8; 8], usize, [u8; 8]) { #[cfg(feature = "usb-cdc-aux")] if r >= aux::LINE_CODING { return self.aux_request(r); }
        let mut out = [0u8; 8];
        let (req, len): ([u8; 8], usize) = match r {
            GET_DEV64 => ([0x80, 6, 0, 1, 0, 0, 64, 0], 64),
            GET_DEV18 => ([0x80, 6, 0, 1, 0, 0, 18, 0], 18),
            GET_CFG9 => ([0x80, 6, 0, 2, 0, 0, 9, 0], 9),
            GET_CFG => {
                let n = self.total_cfg.min(DESC) as u16;
                ([0x80, 6, 0, 2, 0, 0, n as u8, (n >> 8) as u8], n as usize)
            }
            SET_CFG => ([0x00, 9, self.cfg_value, 0, 0, 0, 0, 0], 0),
            LINE_CODING => {
                // dwDTERate 115200, 1 stop bit, no parity, 8 bits.
                out[..7].copy_from_slice(&[0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
                let i = self.comm_if;
                ([0x21, 0x20, 0, 0, i as u8, (i >> 8) as u8, 7, 0], 7)
            }
            // Neither modem line may assert: both can be assigned to SEND/CW.
            _ => {
                debug_assert_eq!(r, LINE_STATE);
                let i = self.comm_if;
                ([0x21, 0x22, tx_guard::cdc_line_state(1) as u8, 0, i as u8, (i >> 8) as u8, 0, 0], 0)
            }
        };
        (req, len, out)
    }

    fn enumerate(&mut self, c: &mut Ctl, r: u8, now: u64) -> Option<u64> {
        let again = Some(now + HOST_LATENCY_NS);
        if self.xfer.is_none() {
            let (req, len, out) = self.request(r);
            let mut x = Ctrl { req, len, data: [0; DESC], done: 0, stage: Stage::Setup };
            x.data[..8].copy_from_slice(&out);
            self.xfer = Some(x);
        }
        let x = self.xfer.as_mut().unwrap();
        let dir_in = x.req[0] & 0x80 != 0;
        match x.stage {
            Stage::Setup => {
                if c.ctrt_pending() {
                    return None;
                }
                c.setup(x.req);
                x.stage = if x.len == 0 { Stage::Status } else { Stage::Data };
                again
            }
            Stage::Data if dir_in => {
                let mut pkt = [0u8; 64];
                match c.ctl_in(&mut pkt) {
                    Tok::Nak => None,
                    Tok::Stall => self.stalled(c, r),
                    Tok::Ack(n) => {
                        let k = n.min(x.len - x.done);
                        x.data[x.done..x.done + k].copy_from_slice(&pkt[..k]);
                        x.done += k;
                        if n < c.dcp_mxps() || x.done >= x.len {
                            x.stage = Stage::StatusEnter;
                        }
                        again
                    }
                }
            }
            Stage::Data => {
                let n = (x.len - x.done).min(c.dcp_mxps());
                let mut pkt = [0u8; 64];
                pkt[..n].copy_from_slice(&x.data[x.done..x.done + n]);
                match c.ctl_out(&pkt[..n]) {
                    Tok::Nak => None,
                    Tok::Stall => self.stalled(c, r),
                    Tok::Ack(_) => {
                        x.done += n;
                        if x.done >= x.len {
                            x.stage = Stage::StatusEnter;
                        }
                        again
                    }
                }
            }
            Stage::StatusEnter => {
                if c.ctrt_pending() {
                    return None;
                }
                c.set_ctsq(if dir_in { 2 } else { 4 });
                x.stage = Stage::Status;
                again
            }
            Stage::Status => match c.ctl_status() {
                Tok::Nak => None,
                Tok::Stall => self.stalled(c, r),
                Tok::Ack(_) => {
                    x.stage = Stage::Finish;
                    self.enumerate(c, r, now)
                }
            },
            Stage::Finish => {
                if c.ctrt_pending() {
                    return None;
                }
                c.set_ctsq(0);
                if r == SET_CFG {
                    c.set_configured(self.cfg_value);
                    self.stats.configured_ns = Some(now);
                }
                self.stats.transfers += 1;
                let x = self.xfer.take().unwrap();
                self.done(r, &x.data[..x.done])
                    .map(|next| {
                        self.phase = Phase::Enum(next);
                        now + HOST_LATENCY_NS
                    })
                    .or_else(|| {
                        self.phase = Phase::Failed(r);
                        None
                    })
            }
        }
    }

    /// A STALL: fatal for a descriptor, shrugged off for the class
    /// requests (a port works without them on every host).
    fn stalled(&mut self, c: &mut Ctl, r: u8) -> Option<u64> {
        self.stats.stalls += 1;
        self.xfer = None;
        c.ctsq = 0;
        if r >= LINE_CODING {
            self.phase = Phase::Enum(r + 1);
            return Some(0);
        }
        self.phase = Phase::Failed(r);
        None
    }

    /// The request after `r`, given what it returned; None if that makes
    /// no sense.
    fn done(&mut self, r: u8, d: &[u8]) -> Option<u8> {
        match r {
            GET_DEV64 => (d.len() >= 8 && d[1] == 1).then_some(SET_ADDR),
            GET_DEV18 => (d.len() >= 18 && d[1] == 1).then_some(GET_CFG9),
            GET_CFG9 => {
                if d.len() < 9 || d[1] != 2 {
                    return None;
                }
                self.total_cfg = u16::from_le_bytes([d[2], d[3]]) as usize;
                self.cfg_value = d[5];
                Some(GET_CFG)
            }
            GET_CFG => self.parse_config(d).then_some(SET_CFG),
            _ => Some(r + 1),
        }
    }

    /// The first CDC data interface's bulk endpoints, and the interface
    /// before it as the communication interface.
    fn parse_config(&mut self, d: &[u8]) -> bool {
        let mut i = 0;
        let mut last_comm: Option<u16> = None;
        let mut in_data = false;
        let (mut out, mut inn) = (0u8, 0u8);
        while i + 2 <= d.len() {
            let len = d[i] as usize;
            if len < 2 || i + len > d.len() {
                break;
            }
            match d[i + 1] {
                4 if len >= 9 => {
                    if in_data && out != 0 && inn != 0 {
                        break;
                    }
                    let class = d[i + 5];
                    in_data = class == 0x0a && last_comm.is_some();
                    if class == 0x02 {
                        last_comm = Some(d[i + 2] as u16);
                    }
                }
                5 if len >= 7 && in_data => {
                    let (addr, attr) = (d[i + 2], d[i + 3]);
                    if attr & 3 == 2 {
                        if addr & 0x80 != 0 && inn == 0 {
                            inn = addr & 0xf;
                        } else if addr & 0x80 == 0 && out == 0 {
                            out = addr & 0xf;
                        }
                    }
                }
                _ => {}
            }
            i += len;
        }
        if out == 0 || inn == 0 {
            return false;
        }
        self.ep_out = out;
        self.ep_in = inn;
        self.comm_if = last_comm.unwrap_or(0); #[cfg(feature = "usb-cdc-aux")] self.parse_aux_config(d);
        true
    }

    /// The open port: one OUT packet if there is something to send, and
    /// every IN endpoint with data read once.
    fn run(&mut self, c: &mut Ctl, now: u64) -> Option<u64> {
        let mut moved = false; #[cfg(feature = "usb-cdc-aux")] let aux_wake = self.run_aux(c, now);
        // A paced message waits for the last one's answer, then the gap.
        let hold = match self.awaiting {
            Some(t) if now < t => Some(t),
            _ => (now < self.next_ok).then_some(self.next_ok),
        };
        if hold.is_none() && !self.tx.is_empty() {
            let mut pkt = [0u8; 64];
            let mxps = c.pipe_for(self.ep_out, false).map_or(64, |n| c.pipes[n].mxps()).min(64);
            let mut n = 0;
            // Peek: the bytes leave the queue only once the device took them.
            let mut q = self.tx.clone();
            let end = self.pace.map(|p| p.0);
            let mut whole = false;
            while n < mxps {
                let Some(b) = q.pop() else { break };
                pkt[n] = b;
                n += 1;
                if Some(b) == end {
                    whole = true;
                    break;
                }
            }
            if let Tok::Ack(k) = c.bulk_out(self.ep_out, &pkt[..n]) {
                for _ in 0..k {
                    self.tx.pop();
                }
                if let (true, Some((_, timeout))) = (whole, self.pace) {
                    self.awaiting = Some(now + timeout);
                }
                self.stats.packets_out += 1;
                self.stats.bytes_out += k as u64;
                moved = true;
            }
        }
        let ready = c.in_ready();
        for n in 1..16 {
            if ready & (1 << n) == 0 {
                continue;
            }
            let ours = c.pipe_ep(n) == self.ep_in; #[cfg(feature = "usb-cdc-aux")] if self.aux.as_ref().is_some_and(|p| p.ep_in != 0 && p.ep_in == c.pipe_ep(n)) { continue; }
            let mut pkt = [0u8; 64];
            if ours {
                let mxps = c.pipes[n].mxps().min(64);
                if RX_BYTES - self.rx.len() < mxps {
                    // No room: the device's packet waits (NAK), and the
                    // board kicks us once it has taken bytes.
                    continue;
                }
            }
            if let Tok::Ack(k) = c.pipe_in(n, &mut pkt) {
                moved = true;
                if ours {
                    for &b in &pkt[..k] {
                        self.rx.push(b);
                    }
                    if self.pace.is_some_and(|p| pkt[..k].contains(&p.0)) {
                        self.awaiting = None;
                        self.next_ok = now + PACE_GAP_NS;
                    }
                    self.stats.packets_in += 1;
                    self.stats.bytes_in += k as u64;
                } else {
                    self.stats.dropped_in += k as u64;
                }
            }
        }
        // Asked back for the end of a hold only while a message waits.
        // (Not while the device NAKs: its re-arming is a register write,
        // which brings the host back without a timer.)
        let held = if self.tx.is_empty() { None } else {
            match self.awaiting {
                Some(t) if now < t => Some(t),
                _ => (now < self.next_ok).then_some(self.next_ok),
            }
        };
        let soon = moved.then_some(now + HOST_LATENCY_NS); #[cfg(feature = "usb-cdc-aux")] let soon = aux::earlier(soon, aux_wake);
        match (soon, held) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

// Keep the additions above on their existing lines: panic source locations
// are part of the 7300/9700 images. With this feature off their host's
// layout, code and source locations stay as before (standalone_hashes.sh).
// `aux` is a reserved device name on Windows (git cannot even check out a file
// called aux.rs), so the source file is auxiliary.rs; the module is still reached
// as `aux` through the alias below, so every call site stays unchanged.
#[cfg(feature = "usb-cdc-aux")]
mod auxiliary;
#[cfg(feature = "usb-cdc-aux")]
use auxiliary as aux;
#[cfg(feature = "usb-cdc-aux")]
pub use aux::CdcPort;

#[cfg(feature = "usb-hotplug")]
mod hotplug;

#[cfg(test)]
mod safety_tests {
    use super::*;

    #[test]
    fn cdc_discovery_never_selects_the_uac_microphone_out_endpoint() {
        // Invented USB AudioStreaming interface and isochronous OUT EP7.
        let audio = [9, 4, 2, 1, 1, 1, 2, 0, 0, 7, 5, 7, 1, 192, 0, 1];
        let mut h = CdcHost::new();
        assert!(!h.parse_config(&audio));
        assert_eq!(h.ep_out, 0);
        let mut composite = [
            9, 4, 0, 0, 0, 2, 2, 1, 0, // CDC communication
            9, 4, 1, 0, 2, 0x0a, 0, 0, 0, // CDC data
            7, 5, 1, 2, 64, 0, 0,
            7, 5, 0x82, 2, 64, 0, 0,
        ].to_vec();
        composite.extend(audio);
        assert!(h.parse_config(&composite));
        assert_eq!((h.ep_out, h.ep_in), (1, 2));
        assert_ne!(h.ep_out, 7);
    }
}

#[cfg(test)]
#[path = "../../../../tests/support/fuzz.rs"]
mod fuzz_input;
#[test]
fn fuzz_cdc_descriptors_and_stream_queues() {
    let mut f = fuzz_input::Fuzz(0x434443);
    // Independently constructed CDC interfaces and bulk endpoints.
    let seed = [
        9, 2, 41, 0, 2, 1, 0, 0x80, 50, 9, 4, 0, 0, 0, 2, 2, 1, 0, 9, 4, 1, 0, 2, 10, 0, 0, 0, 7,
        5, 1, 2, 64, 0, 0, 7, 5, 0x82, 2, 64, 0, 0,
    ];
    let mut h = CdcHost::new();
    let mut c = Ctl::new();
    let mut output = [0; 2048];
    for i in 0..fuzz_input::cases() {
        let bytes = f.mutate(&seed, 2048);
        h.parse_config(&bytes);
        assert!(h.ep_in < 16 && h.ep_out < 16);
        for &b in &bytes {
            h.tx.push(b);
        }
        h.phase = Phase::Running;
        h.step(&mut c, i as u64 * 1_000_000);
        assert!(h.tx.len() <= TX_BYTES && h.rx.len() <= RX_BYTES);
        for b in &mut output {
            if let Some(v) = h.rx.pop() {
                *b = v;
            } else {
                break;
            }
        }
    }
    assert!(h.parse_config(&seed));
    assert_eq!((h.ep_out, h.ep_in), (1, 2));
}
