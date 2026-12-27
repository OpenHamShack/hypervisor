//! The controller and the host stand-in together, driven by a small
//! function driver written to what 705E140 is known to do with USB0 (the
//! facts in notes/ic705.md, "CI-V over USB"): interrupt-driven, DCP on
//! CFIFO with 32-bit access, PIPE1 (EP1 OUT) bulk with CNTMD and SHTNAK
//! armed for one transaction at a time and read on D0FIFO, its counter
//! read back expecting 0; PIPE2 (EP2 IN) written on D1FIFO. Its "radio"
//! answers a few CI-V commands from a byte-stream frame assembler.
//!
//! The descriptors are built here from the layout the facts give (two
//! CDC-ACM functions behind IADs, 141 bytes), not taken from any image.

use super::host::{CdcHost, Phase};
#[cfg(feature = "usb-cdc-aux")]
use super::host::CdcPort;
use super::*;
use hv_core::mmio::testkit::{Irqs, Ram};
use std::vec::Vec;

const IRQ: u32 = 73;

fn device_desc() -> Vec<u8> {
    vec![18, 1, 0x00, 0x02, 0xef, 0x02, 0x01, 64, 0x26, 0x0c, 0x36, 0x00, 0x00, 0x01, 1, 4, 3, 1]
}

fn config_desc() -> Vec<u8> {
    let mut d = vec![9, 2, 0, 0, 4, 1, 0, 0xc0, 0];
    for f in 0..2u8 {
        let (c, dat) = (2 * f, 2 * f + 1);
        let (notif, out, inn) = if f == 0 { (0x83, 0x01, 0x82) } else { (0x86, 0x04, 0x85) };
        d.extend([8, 11, c, 2, 2, 2, 1, 0]); // IAD
        d.extend([9, 4, c, 0, 1, 2, 2, 1, 0]); // comm interface
        d.extend([5, 0x24, 0, 0x10, 0x01]); // header
        d.extend([5, 0x24, 1, 3, dat]); // call management
        d.extend([4, 0x24, 2, 2]); // ACM
        d.extend([5, 0x24, 6, c, dat]); // union
        d.extend([7, 5, notif, 3, 16, 0, 16]);
        d.extend([9, 4, dat, 0, 2, 0x0a, 0, 0, 0]); // data interface
        d.extend([7, 5, out, 2, 64, 0, 0]);
        d.extend([7, 5, inn, 2, 64, 0, 0]);
    }
    let n = d.len() as u16;
    d[2] = n as u8;
    d[3] = (n >> 8) as u8;
    assert_eq!(n, 141, "the layout the facts give");
    d
}

/// The driver's view: what it has seen and done.
#[derive(Default)]
struct Drv {
    setups: Vec<[u8; 8]>,
    line_coding: Vec<u8>,
    line_state: Option<u16>,
    aux_line_coding: Vec<u8>,
    aux_line_state: Option<u16>,
    stall_line_state: bool,
    aux_received: Vec<u8>,
    aux_packets: Vec<(u64, Vec<u8>)>,
    aux_reply: Vec<u8>,
    /// The control read in progress: what is left to send.
    ctl_out: Vec<u8>,
    ctl_write: Option<[u8; 8]>,
    configured: bool,
    /// The CI-V frame assembler's partial frame, and the replies queued.
    frame: Vec<u8>,
    reply: Vec<u8>,
    /// Commands the radio took, whole frames.
    commands: Vec<Vec<u8>>,
    trn_after_read: Vec<u16>,
    freq: [u8; 5],
    /// The last reply's USB write has not completed (705E140's per-function
    /// write-busy flag, +0x09 of its packet record, cleared on BEMP).
    inflight: bool,
    /// Replies thrown away because a write was in progress: 0x2002aa0c
    /// calls the CDC write (0x2010f340) and ignores its refusal.
    dropped: u32,
}

struct Rig {
    u: Usb,
    irqs: Irqs,
    ram: Ram,
    now: u64,
    d: Drv,
}

impl Rig {
    fn new() -> Rig {
        Rig::with(CdcHost::new().paced(0xfd, 50_000_000))
    }
    fn with(h: CdcHost) -> Rig {
        let mut u = Usb::new(0);
        u.plug_cdc_host(h);
        let d = Drv { freq: [0x00, 0x00, 0x10, 0x14, 0x00], ..Default::default() };
        Rig { u, irqs: Irqs::default(), ram: Ram::new(0, 4), now: 0, d }
    }
    fn ctx(&self) -> Ctx {
        Ctx { now_ns: self.now }
    }
    fn upd(&mut self) {
        let c = self.ctx();
        self.u.update(&c, &mut Io { irq: &mut self.irqs, mem: &mut self.ram });
    }
    fn r(&mut self, off: u32, size: u8) -> u32 {
        let c = self.ctx();
        let v = self.u.read(&c, off, size);
        self.upd();
        v
    }
    fn w(&mut self, off: u32, size: u8, v: u32) {
        let c = self.ctx();
        self.u.write(&c, off, size, v);
        self.upd();
    }
    fn r16(&mut self, off: u32) -> u16 {
        self.r(off, 2) as u16
    }
    fn w16(&mut self, off: u32, v: u16) {
        self.w(off, 2, v as u32)
    }

    /// The driver's start: module on, interrupts, D+ pull-up.
    fn start(&mut self) {
        self.w16(SYSCFG0, USBE);
        self.w16(INTENB0, 0x8000 | 0x1000 | 0x0800 | 0x0400 | 0x0100);
        self.w16(BRDYENB, 0xffff);
        self.w16(BEMPENB, 0xffff);
        self.w16(SYSCFG0, USBE | DPRPU);
    }

    /// Let time pass to `until`, running the driver's interrupt handler
    /// whenever the line is high, as the GIC would.
    fn run(&mut self, until: u64) {
        let mut guard = 0;
        while self.now < until {
            guard += 1;
            assert!(guard < 1_000_000, "runaway");
            if self.irqs.high(IRQ) {
                self.isr();
                continue;
            }
            self.now = match self.u.next_event_ns() {
                Some(t) if t <= until => t.max(self.now),
                _ => until,
            };
            self.upd();
        }
    }

    fn isr(&mut self) {
        let sts = self.r16(INTSTS0);
        let enb = self.r16(INTENB0);
        let s = sts & enb;
        if s & VBINT != 0 {
            self.w16(INTSTS0, !VBINT);
            #[cfg(feature = "usb-hotplug")]
            if sts & VBSTS == 0 {
                self.driver_disconnect();
                self.w16(SYSCFG0, USBE);
            } else {
                self.w16(SYSCFG0, USBE | DPRPU);
            }
        }
        if s & DVST != 0 {
            self.w16(INTSTS0, !DVST);
            #[cfg(feature = "usb-hotplug")]
            if (sts >> 4) & 7 == 1 { self.driver_disconnect(); }
        }
        if s & CTRT != 0 {
            // 705E140's handler: CTRT cleared first, VALID kept (0xf008
            // pattern), then the stage acted on.
            self.w16(INTSTS0, !CTRT);
            self.ctrt(sts);
        }
        let brdy = self.r16(BRDYSTS) & self.r16(BRDYENB);
        let bemp = self.r16(BEMPSTS) & self.r16(BEMPENB);
        if brdy != 0 {
            self.w16(BRDYSTS, !brdy);
        }
        if bemp != 0 {
            self.w16(BEMPSTS, !bemp);
        }
        if bemp & 1 != 0 {
            self.dcp_send();
        }
        if brdy & 1 != 0 {
            self.dcp_receive();
        }
        if brdy & 2 != 0 {
            self.bulk_read();
        }
        if bemp & 4 != 0 && self.d.reply.is_empty() {
            self.d.inflight = false;
        }
        if bemp & 4 != 0 || brdy & 4 != 0 {
            self.bulk_write();
        }
        if brdy & 8 != 0 {
            self.aux_read();
        }
        if bemp & 16 != 0 || brdy & 16 != 0 {
            self.aux_write();
        }
    }

    fn ctrt(&mut self, sts: u16) {
        let ctsq = sts & 7;
        if sts & VALID != 0 && matches!(ctsq, 1 | 3 | 5) {
            let mut req = [0u8; 8];
            for i in 0..4u32 {
                let v = self.r16(USBREQ + 2 * i);
                req[2 * i as usize] = v as u8;
                req[2 * i as usize + 1] = (v >> 8) as u8;
            }
            self.w16(INTSTS0, !VALID & 0xf800);
            self.d.setups.push(req);
            self.request(req, ctsq);
        }
        if ctsq == 2 || ctsq == 4 {
            if ctsq == 4
                && let Some(r) = self.d.ctl_write.take()
                && r[1] == 0x20 {
                // the data arrived in dcp_receive
            }
            self.w16(DCPCTR, PID_BUF | CCPL);
        }
    }

    fn request(&mut self, req: [u8; 8], ctsq: u16) {
        let wvalue = u16::from_le_bytes([req[2], req[3]]);
        let wlen = u16::from_le_bytes([req[6], req[7]]) as usize;
        match (req[0], req[1]) {
            (0x80, 6) => {
                let mut d = match wvalue >> 8 {
                    1 => device_desc(),
                    2 => config_desc(),
                    _ => {
                        self.w16(DCPCTR, 2);
                        return;
                    }
                };
                d.truncate(wlen);
                self.d.ctl_out = d;
                self.w16(CFIFOSEL, ISEL | MBW32);
                self.dcp_send();
                self.w16(DCPCTR, PID_BUF);
            }
            (0x00, 9) => {
                self.configure();
                self.w16(DCPCTR, PID_BUF | CCPL);
            }
            (0x21, 0x22) => {
                if self.d.stall_line_state {
                    self.w16(DCPCTR, 2);
                    return;
                }
                match req[4] {
                    0 => self.d.line_state = Some(wvalue),
                    2 => self.d.aux_line_state = Some(wvalue),
                    i => panic!("unknown CDC communication interface {i}"),
                }
                self.w16(DCPCTR, PID_BUF | CCPL);
            }
            (0x21, 0x20) => {
                self.d.ctl_write = Some(req);
                self.w16(CFIFOSEL, MBW32);
                self.w16(DCPCTR, PID_BUF);
            }
            _ => {
                assert_ne!(req[1], 5, "SET_ADDRESS reached the driver");
                let _ = ctsq;
                self.w16(DCPCTR, 2);
            }
        }
    }

    /// The next packet of a control read on CFIFO, 32 bits at a time and
    /// the tail a byte at a time at +3 (8-bit port), then BVAL if short.
    fn dcp_send(&mut self) {
        if self.d.ctl_out.is_empty() {
            return;
        }
        let n = self.d.ctl_out.len().min(64);
        let pkt: Vec<u8> = self.d.ctl_out.drain(..n).collect();
        self.w16(CFIFOSEL, ISEL | MBW32);
        let mut i = 0;
        while i + 4 <= n {
            self.w(CFIFO, 4, u32::from_le_bytes(pkt[i..i + 4].try_into().unwrap()));
            i += 4;
        }
        self.tail(CFIFO, &pkt[i..]);
        if n < 64 {
            self.w16(CFIFOCTR, BVAL);
        }
    }

    /// A packet's last one to three bytes, as 705E140 writes them with the
    /// port left at 32 bits (0x202464e8-0x20246544): STRB at +3; STRH at
    /// +2; or STRH at +2 then STRB at +1.
    fn tail(&mut self, port: u32, t: &[u8]) {
        match *t {
            [] => {}
            [a] => self.w(port + 3, 1, a as u32),
            [a, b] => self.w(port + 2, 2, u16::from_le_bytes([a, b]) as u32),
            [a, b, c] => {
                self.w(port + 2, 2, u16::from_le_bytes([a, b]) as u32);
                self.w(port + 1, 1, c as u32);
            }
            _ => unreachable!(),
        }
    }

    fn dcp_receive(&mut self) {
        self.w16(CFIFOSEL, MBW32);
        let ctr = self.r16(CFIFOCTR);
        assert!(ctr & FRDY != 0);
        let n = (ctr & 0xfff) as usize;
        let mut got = Vec::new();
        while got.len() < n {
            let w = self.r(CFIFO, 4).to_le_bytes();
            got.extend_from_slice(&w[..(n - got.len()).min(4)]);
        }
        match self.d.ctl_write.unwrap()[4] {
            0 => self.d.line_coding.extend(got),
            2 => self.d.aux_line_coding.extend(got),
            i => panic!("unknown CDC communication interface {i}"),
        }
    }

    fn configure(&mut self) {
        let pipes: [(u32, u16, u16); 6] = [
            (1, TYPE_BULK | DBLB | CNTMD | SHTNAK | 1, 15 << 10),
            (2, TYPE_BULK | DIR | 2, 7 << 10),
            (3, TYPE_BULK | 4, 0),
            (4, TYPE_BULK | DIR | 5, 0),
            (6, TYPE_INT | DIR | 3, 0),
            (7, TYPE_INT | DIR | 6, 0),
        ];
        for (n, cfg, buf) in pipes {
            self.w16(PIPESEL, n as u16);
            self.w16(PIPECFG, cfg);
            self.w16(PIPEBUF, buf);
            self.w16(PIPEMAXP, if cfg & TYPE_INT != 0 { 16 } else { 64 });
        }
        self.d.configured = true;
        self.arm();
        // B's independent OUT plane (PIPE3, EP4).
        self.w16(0x74, PID_BUF);
    }

    /// One transaction on PIPE1: TRCLR, TRNCNT 1, TRENB, then BUF.
    fn arm(&mut self) {
        self.w16(0x90, TRCLR);
        self.w16(0x92, 1);
        self.w16(0x90, TRENB);
        self.w16(PIPE1CTR, PID_BUF);
    }

    fn bulk_read(&mut self) {
        self.w16(D0FIFOSEL, MBW32 | 1);
        let ctr = self.r16(D0FIFOCTR);
        assert!(ctr & FRDY != 0, "BRDY without data");
        let n = (ctr & 0xfff) as usize;
        let mut got = Vec::new();
        while got.len() < n {
            let w = self.r(D0FIFO, 4).to_le_bytes();
            got.extend_from_slice(&w[..(n - got.len()).min(4)]);
        }
        let trn = self.r16(0x92);
        self.d.trn_after_read.push(trn);
        self.w16(D0FIFOSEL, 0);
        for b in got {
            self.civ_byte(b);
        }
        self.arm();
        self.bulk_write();
    }

    /// The radio: a byte-stream CI-V assembler, as 0x20029ea0 is.
    fn civ_byte(&mut self, b: u8) {
        if b == 0xfe && self.d.frame.last() != Some(&0xfe) && !self.d.frame.is_empty() {
            self.d.frame.clear();
        }
        self.d.frame.push(b);
        if b != 0xfd {
            return;
        }
        let f = std::mem::take(&mut self.d.frame);
        if f.len() < 6 || f[0] != 0xfe || f[1] != 0xfe || f[2] != 0xa4 {
            return;
        }
        let from = f[3];
        let body = &f[4..f.len() - 1];
        let mut r = vec![0xfe, 0xfe, from, 0xa4];
        match body {
            [0x03] => {
                r.push(0x03);
                r.extend(self.d.freq);
            }
            [0x05, rest @ ..] if rest.len() == 5 => {
                self.d.freq.copy_from_slice(rest);
                r.push(0xfb);
            }
            [0x16, 0x22] => r.extend([0x16, 0x22, 0x00]),
            [0x1a, 0x00, ..] => {
                r.extend([0x1a, 0x00]);
                r.extend((0..116).map(|i| i as u8 & 0x7f));
            }
            _ => r.push(0xfa),
        }
        r.push(0xfd);
        self.d.commands.push(f);
        if self.d.inflight || !self.d.reply.is_empty() {
            self.d.dropped += 1;
            return;
        }
        self.d.reply.extend(r);
    }

    /// PIPE2 on D1FIFO: a packet if the plane is the CPU's.
    fn bulk_write(&mut self) {
        if self.d.reply.is_empty() {
            return;
        }
        self.w16(D1FIFOSEL, MBW32 | 2);
        if self.r16(D1FIFOCTR) & FRDY == 0 {
            return;
        }
        let n = self.d.reply.len().min(64);
        let pkt: Vec<u8> = self.d.reply.drain(..n).collect();
        let mut i = 0;
        while i + 4 <= n {
            self.w(D1FIFO, 4, u32::from_le_bytes(pkt[i..i + 4].try_into().unwrap()));
            i += 4;
        }
        self.tail(D1FIFO, &pkt[i..]);
        if n < 64 {
            self.w16(D1FIFOCTR, BVAL);
        }
        self.d.inflight = true;
        self.w16(0x72, PID_BUF);
    }

    /// Port B uses PIPE3/4 (EP4 OUT, EP5 IN). Its arbitrary bytes are
    /// recorded verbatim; no CI-V responder or framing is shared with A.
    fn aux_read(&mut self) {
        self.w16(D0FIFOSEL, MBW32 | 3);
        let ctr = self.r16(D0FIFOCTR);
        assert_ne!(ctr & FRDY, 0);
        let n = (ctr & 0xfff) as usize;
        let mut got = Vec::new();
        while got.len() < n {
            let w = self.r(D0FIFO, 4).to_le_bytes();
            got.extend_from_slice(&w[..(n - got.len()).min(4)]);
        }
        self.w16(D0FIFOSEL, 0);
        self.d.aux_received.extend(&got);
        self.d.aux_packets.push((self.now, got));
    }

    fn aux_write(&mut self) {
        if self.d.aux_reply.is_empty() {
            return;
        }
        self.w16(D1FIFOSEL, MBW32 | 4);
        if self.r16(D1FIFOCTR) & FRDY == 0 {
            return;
        }
        let n = self.d.aux_reply.len().min(64);
        let pkt: Vec<u8> = self.d.aux_reply.drain(..n).collect();
        let mut i = 0;
        while i + 4 <= n {
            self.w(D1FIFO, 4, u32::from_le_bytes(pkt[i..i + 4].try_into().unwrap()));
            i += 4;
        }
        self.tail(D1FIFO, &pkt[i..]);
        if n < 64 {
            self.w16(D1FIFOCTR, BVAL);
        }
        self.w16(0x76, PID_BUF);
    }

    #[cfg(feature = "usb-cdc-aux")]
    fn send_aux(&mut self, bytes: &[u8]) {
        for &b in bytes {
            assert!(self.host().aux.as_mut().unwrap().tx.push(b));
        }
        self.u.kick();
        self.upd();
    }

    #[cfg(feature = "usb-cdc-aux")]
    fn received_aux(&mut self) -> Vec<u8> {
        let mut v = Vec::new();
        while let Some(b) = self.host().aux.as_mut().unwrap().rx.pop() {
            v.push(b);
        }
        self.u.kick();
        self.upd();
        v
    }

    #[cfg(feature = "usb-cdc-aux")]
    fn enumerated_aux() -> Rig {
        Rig::enumerated_with(CdcHost::new().paced(0xfd, 50_000_000).with_aux(CdcPort::new()))
    }

    fn host(&mut self) -> &mut CdcHost {
        self.u.host.as_mut().unwrap()
    }

    fn send(&mut self, b: &[u8]) {
        for &x in b {
            assert!(self.host().tx.push(x));
        }
        self.u.kick();
        self.upd();
    }

    fn received(&mut self) -> Vec<u8> {
        let mut v = Vec::new();
        while let Some(b) = self.host().rx.pop() {
            v.push(b);
        }
        v
    }

    fn enumerated() -> Rig {
        Rig::enumerated_with(CdcHost::new().paced(0xfd, 50_000_000))
    }
    fn enumerated_with(h: CdcHost) -> Rig {
        let mut r = Rig::with(h);
        r.start();
        r.run(300_000_000);
        r
    }
}

#[test]
fn a_cdc_host_enumerates_the_function_and_opens_port_a_with_both_keying_lines_inactive() {
    let mut r = Rig::enumerated();
    let h = r.host();
    assert_eq!(h.phase, Phase::Running);
    assert_eq!((h.ep_out, h.ep_in, h.comm_if), (1, 2, 0), "the first CDC function is port A");
    let configured = h.stats.configured_ns.unwrap();
    assert_eq!((h.stats.resets, h.stats.stalls), (1, 0));
    // Reset 100 ms after the pull-up; configured soon after.
    assert!(configured > ATTACH && configured < ATTACH + 150_000_000, "configured at {configured}");
    assert_eq!(r.u.ctl.dvsq(), 3);
    assert_eq!(r.u.ctl.usbaddr, 1, "SET_ADDRESS answered by the hardware");
    let reqs: Vec<(u8, u8, u16)> = r.d.setups.iter().map(|s| (s[0], s[1], u16::from_le_bytes([s[6], s[7]]))).collect();
    assert_eq!(reqs, [(0x80, 6, 64), (0x80, 6, 18), (0x80, 6, 9), (0x80, 6, 141), (0, 9, 0), (0x21, 0x20, 7), (0x21, 0x22, 0)]);
    // TX gate removed (21 Dec 2026): tx_guard::cdc_line_state() is a
    // pass-through now (Part 1) - DTR asserts like the real radio's USB
    // host side would, since there is no RF output for it to key.
    assert_eq!(r.d.line_state, Some(1), "DTR on, RTS off");
    assert_eq!(r.d.line_coding, [0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
    assert_eq!(r.u.ctl.ctsq(), 0);
}

const ATTACH: u64 = super::host::ATTACH_NS;

#[test]
fn a_rebuilt_function_reenumerates_and_paces_civ_on_the_new_clock() {
    let mut r = Rig::enumerated();
    let query = [0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd];
    let reply = [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd];
    r.run(600_000_000_000);
    for _ in 0..2 {
        // Leave an old-time pacing deadline and unsent bytes behind.
        r.send(&[0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd]);
        r.run(r.now + 1_000_000);
        r.send(&query);
        assert!(!r.host().tx.is_empty());
        // fwup rebuilds the entire SoC and the 705 constructor plugs in a
        // new paced host. The cable is present before the driver starts.
        let addr = &mut r.u as *mut Usb;
        unsafe { addr.write(Usb::new(0)) };
        r.u.plug_cdc_host(CdcHost::new().paced(0xfd, 50_000_000));
        r.irqs = Irqs::default();
        r.d = Drv { freq: [0x00, 0x00, 0x10, 0x14, 0x00], ..Default::default() };
        r.now = 0;
        assert_eq!(r.r16(INTSTS0) & (VBSTS | VBINT), VBSTS);
        r.send(&query); // queued before enumeration
        r.start();
        r.run(300_000_000);
        assert_eq!(r.host().phase, Phase::Running);
        assert_eq!(r.host().stats.resets, 1);
        assert_eq!(r.d.line_state, Some(1), "DTR on, RTS off after every restart");
        assert_eq!(r.d.setups.len(), 7, "the descriptors and class requests ran again");
        assert_eq!(r.received(), reply);
        // Both queued reads must be answered, in separate OUT packets:
        // this driver drops a reply produced while its last write is busy.
        let before = r.host().stats.packets_out;
        r.send(&query.repeat(2));
        r.run(r.now + 10_000_000);
        assert_eq!(r.received(), reply.repeat(2));
        assert_eq!(r.host().stats.packets_out - before, 2);
        assert_eq!(r.d.dropped, 0);
    }
}

#[test]
fn a_civ_frame_in_gives_the_radios_answer_out() {
    let mut r = Rig::enumerated();
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd]);
    assert_eq!(r.d.trn_after_read, [0], "PIPE1TRN reads 0 once a transfer ended");
    // Set, then read back.
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x05, 0x00, 0x00, 0x20, 0x14, 0x00, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0xfb, 0xfd]);
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0x00, 0x00, 0x20, 0x14, 0x00, 0xfd]);
}

#[test]
fn twenty_polls_back_to_back_get_twenty_answers_and_two_frames_in_one_packet_two_replies() {
    let mut r = Rig::enumerated();
    let q = [0xfe, 0xfe, 0xa4, 0xe0, 0x16, 0x22, 0xfd];
    let mut all = Vec::new();
    for _ in 0..20 {
        all.extend(q);
    }
    r.send(&all);
    r.run(r.now + 50_000_000);
    let a = [0xfe, 0xfe, 0xe0, 0xa4, 0x16, 0x22, 0x00, 0xfd];
    assert_eq!(r.received(), a.repeat(20));
    // 140 bytes: three packets, frames split across them.
    assert_eq!(r.d.commands.len(), 20);
    assert!(r.d.trn_after_read.iter().all(|&t| t == 0));
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd, 0xfe, 0xfe, 0xa4, 0xe0, 0xff, 0xfd]);
    r.run(r.now + 5_000_000);
    let mut want = vec![0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd];
    want.extend([0xfe, 0xfe, 0xe0, 0xa4, 0xfa, 0xfd]);
    assert_eq!(r.received(), want);
}

#[test]
fn a_reply_longer_than_a_packet_arrives_whole() {
    let mut r = Rig::enumerated();
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x1a, 0x00, 0x01, 0x00, 0x00, 0x00, 0xfd]);
    r.run(r.now + 5_000_000);
    let got = r.received();
    assert_eq!(got.len(), 4 + 2 + 116 + 1, "122 bytes, as two packets");
    assert_eq!(&got[..6], [0xfe, 0xfe, 0xe0, 0xa4, 0x1a, 0x00]);
    assert_eq!(got[got.len() - 1], 0xfd);
    assert!(r.host().stats.packets_in >= 2);
}

#[test]
fn the_host_waits_for_room_and_the_device_waits_with_it() {
    let mut r = Rig::enumerated();
    // Fill the host's receive queue nearly full: the device's packet waits.
    for _ in 0..RX_LEFT {
        r.host().rx.push(0);
    }
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.host().stats.packets_in, 0);
    let _ = r.received();
    // The board's `Soc::touch` after taking bytes: the device's update.
    r.u.kick();
    r.upd();
    r.run(r.now + 5_000_000);
    assert_eq!(r.received().len(), 11);
}

const RX_LEFT: usize = super::host::RX_BYTES - 32;

#[test]
fn intsts0_clears_only_written_zeros_in_the_lanes_written_and_not_the_summaries() {
    let mut r = Rig::new();
    r.u.ctl.latched = DVST | CTRT | VALID;
    r.u.ctl.brdysts = 1;
    r.u.ctl.brdyenb = 1;
    r.w(INTSTS0, 1, 0x00); // low byte only: VALID cleared, DVST and CTRT kept
    assert_eq!(r.r16(INTSTS0) & (DVST | CTRT | VALID | BRDY), DVST | CTRT | BRDY);
    r.w16(INTSTS0, 0); // BRDY is a summary: not cleared here
    assert_eq!(r.r16(INTSTS0) & (DVST | CTRT | BRDY), BRDY);
    r.w16(BRDYSTS, 0xfffe);
    assert_eq!(r.r16(INTSTS0) & BRDY, 0);
    assert_ne!(r.r16(INTSTS0) & VBSTS, 0, "the cable's VBUS from power-on");
    assert_eq!(r.r16(INTSTS0) & VBINT, 0, "and no VBUS change to report");
}

#[test]
fn the_transaction_counter_counts_full_packets_and_ends_at_trncnt_or_a_short_one() {
    let mut r = Rig::new();
    r.w16(PIPESEL, 1);
    r.w16(PIPECFG, TYPE_BULK | CNTMD | SHTNAK | 1);
    r.w16(PIPEBUF, 15 << 10);
    r.w16(PIPEMAXP, 64);
    r.w16(0x90, TRCLR);
    r.w16(0x92, 3);
    r.w16(0x90, TRENB);
    r.w16(PIPE1CTR, PID_BUF);
    let full = [0x55u8; 64];
    assert_eq!(r.u.ctl.bulk_out(1, &full), Tok::Ack(64));
    assert_eq!(r.r16(0x92), 1);
    assert_eq!(r.u.ctl.bulk_out(1, &full), Tok::Ack(64));
    assert_eq!(r.r16(0x92), 2);
    assert_eq!(r.r16(BRDYSTS) & 2, 0, "continuous mode: still filling");
    assert_eq!(r.u.ctl.bulk_out(1, &full), Tok::Ack(64));
    assert_eq!(r.r16(0x92), 0, "TRNCNT reached: the count is 0 again");
    assert_eq!(r.r16(BRDYSTS) & 2, 2);
    assert_eq!(r.r16(PIPE1CTR) & PID, PID_NAK, "SHTNAK");
    r.w16(D0FIFOSEL, MBW32 | 1);
    assert_eq!(r.r16(D0FIFOCTR), FRDY | 192);
    for _ in 0..48 {
        assert_eq!(r.r(D0FIFO, 4), 0x5555_5555);
    }
    assert_eq!(r.r16(D0FIFOCTR) & FRDY, 0, "read out: back to the SIE");
    // With TRENB clear, the register reads back what was written.
    r.w16(0x90, 0);
    assert_eq!(r.r16(0x92), 3);
    // A short packet ends a transfer whatever the count.
    r.w16(0x90, TRCLR | TRENB);
    r.w16(PIPE1CTR, PID_BUF);
    assert_eq!(r.u.ctl.bulk_out(1, &full), Tok::Ack(64));
    assert_eq!(r.u.ctl.bulk_out(1, &[1, 2, 3]), Tok::Ack(3));
    assert_eq!(r.r16(0x92), 0);
    assert_eq!(r.u.ctl.bulk_out(1, &[4]), Tok::Nak, "NAK after SHTNAK until re-armed");
}

#[test]
fn a_fifo_access_moves_its_own_width_wherever_it_falls() {
    let mut r = Rig::new();
    r.w16(PIPESEL, 2);
    r.w16(PIPECFG, TYPE_BULK | DIR | CNTMD | 2);
    r.w16(PIPEBUF, 7 << 10);
    // The port at 32 bits throughout, as 705E140 leaves it: a word, then
    // the tails it writes for 1, 2 and 3 bytes.
    r.w16(D1FIFOSEL, MBW32 | 2);
    r.w(D1FIFO, 4, 0x1403_a4e0);
    r.w(D1FIFO + 3, 1, 0xa1);
    r.w(D1FIFO + 2, 2, 0xc3b2);
    r.w(D1FIFO + 2, 2, 0x00fd);
    r.w(D1FIFO + 1, 1, 0x77);
    // A narrower port takes no more than its width from a wider access.
    r.w16(D1FIFOSEL, MBW8 | 2);
    r.w(D1FIFO, 4, 0x5f5e);
    // And big endian puts the first byte high.
    r.w16(D1FIFOSEL, MBW16 | BIGEND | 2);
    r.w(D1FIFO + 2, 2, 0xd4e5);
    r.w16(D1FIFOCTR, BVAL);
    r.w16(0x72, PID_BUF);
    let mut b = [0u8; 64];
    assert_eq!(r.u.ctl.bulk_in(2, &mut b), Tok::Ack(13));
    assert_eq!(&b[..13], [0xe0, 0xa4, 0x03, 0x14, 0xa1, 0xb2, 0xc3, 0xfd, 0x00, 0x77, 0x5e, 0xd4, 0xe5]);
    assert_eq!(r.r16(BEMPSTS) & 4, 4);
    assert_eq!(r.r16(0x72) & BSTS, BSTS, "writable again");
}

#[test]
fn a_full_packet_goes_by_itself_and_bclr_drops_a_half_written_one() {
    let mut r = Rig::new();
    r.w16(PIPESEL, 2);
    r.w16(PIPECFG, TYPE_BULK | DIR | 2);
    assert_eq!(r.r16(BRDYSTS) & 4, 4, "an IN pipe is writable at once");
    r.w16(D1FIFOSEL, MBW32 | 2);
    for i in 0..16u32 {
        r.w(D1FIFO, 4, i);
    }
    assert_eq!(r.r16(0x72) & INBUFM, INBUFM, "64 bytes: committed without BVAL");
    assert_eq!(r.r16(D1FIFOCTR) & FRDY, 0);
    r.w16(0x72, PID_BUF);
    let mut b = [0u8; 64];
    assert_eq!(r.u.ctl.bulk_in(2, &mut b), Tok::Ack(64));
    r.w(D1FIFO, 4, 7);
    r.w16(D1FIFOCTR, BCLR);
    assert_eq!(r.u.ctl.bulk_in(2, &mut b), Tok::Nak);
}

#[test]
fn pid_and_ccpl_hold_while_valid_and_the_status_stage_waits_for_ccpl() {
    let mut r = Rig::new();
    r.u.ctl.setup([0x00, 9, 1, 0, 0, 0, 0, 0]);
    assert_eq!(r.u.ctl.ctsq(), 5);
    r.w16(DCPCTR, PID_BUF | CCPL);
    assert_eq!(r.r16(DCPCTR) & (PID | CCPL), 0, "VALID still set");
    assert_eq!(r.u.ctl.ctl_status(), Tok::Nak);
    r.w16(INTSTS0, !VALID);
    r.w16(DCPCTR, PID_BUF);
    assert_eq!(r.u.ctl.ctl_status(), Tok::Nak, "no CCPL yet");
    r.w16(DCPCTR, PID_BUF | CCPL);
    assert_eq!(r.u.ctl.ctl_status(), Tok::Ack(0));
    r.w16(DCPCTR, 2);
    assert_eq!(r.u.ctl.ctl_status(), Tok::Stall);
}

#[test]
fn the_line_follows_enabled_status_only() {
    let mut r = Rig::new();
    r.u.ctl.latched = DVST;
    r.upd();
    assert!(!r.irqs.high(IRQ));
    r.w16(INTENB0, 0x1000);
    assert!(r.irqs.high(IRQ));
    r.w16(INTSTS0, !DVST);
    assert!(!r.irqs.high(IRQ));
}

#[test]
fn hot_plug_latches_vbint() {
    let mut u = Usb::new(0);
    u.set_vbus(true);
    assert_eq!(u.intsts0() & (VBINT | VBSTS), VBINT | VBSTS);
}

#[test]
fn reset_values_and_an_idle_port_without_a_cable() {
    let t = Ctx { now_ns: 0 };
    let mut u = Usb::new(1);
    assert_eq!(u.irq(), 74);
    assert_eq!((u.read(&t, SYSCFG0, 2), u.read(&t, BUSWAIT, 2)), (0x0020, 0x0f0f));
    assert_eq!(u.read(&t, DCPMAXP, 2), 0x0040);
    // A driver enabling the controller and pulling D+ up sees no host: SE0,
    // no VBUS, no frames, nothing to clear.
    u.write(&t, SYSCFG0, 2, 0x0031);
    assert_eq!(u.read(&t, SYSCFG0, 2), 0x0031, "settings are held");
    assert_eq!(u.read(&t, SYSSTS0, 2) & 3, 0, "LNST: SE0");
    assert_eq!(u.read(&t, INTSTS0, 2) & VBSTS as u32, 0, "VBSTS: no VBUS");
    u.write(&t, INTSTS0, 2, 0xffff);
    assert_eq!(u.read(&t, INTSTS0, 4), 0, "INTSTS0/1: nothing set");
    assert_eq!(u.read(&t, FRMNUM, 4), 0, "FRMNUM/UFRMNUM: no SOFs");
    u.write(&t, CFIFO, 4, 0x1234_5678);
    assert_eq!(u.read(&t, CFIFO, 4), 0);
    let mut irqs = Irqs::default();
    let mut ram = Ram::new(0, 4);
    u.write(&t, INTENB0, 2, 0xffff);
    u.update(&Ctx { now_ns: 1_000_000_000 }, &mut Io { irq: &mut irqs, mem: &mut ram });
    assert!(irqs.levels.values().all(|&h| !h) && irqs.pulses.is_empty());
    assert_eq!(u.next_event_ns(), None);
}

/// The Pi 4's first run (civ705-1): the stream controller's NB/RIT reads
/// were answered and a network client's frequency read never was. The
/// mux let the client's frame go while the deck's read still waited in the
/// host, and the two went to the radio in one packet; the radio answered
/// the first, and its answer to the second was refused while the first was
/// still on the wire and thrown away (0x2002aa0c ignores the CDC write's
/// refusal). An unpaced host shows that loss; the paced one, which the
/// IC-705's board uses, answers both, in order.
#[test]
fn a_second_frame_before_the_first_is_answered_loses_its_answer_unless_paced() {
    let poll = [0xfe, 0xfe, 0xa4, 0xe9, 0x21, 0x01, 0xfd];
    let read = [0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd];
    let freq = [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd];

    let mut r = Rig::enumerated_with(CdcHost::new());
    r.send(&[&poll[..], &read[..]].concat());
    r.run(r.now + 10_000_000);
    assert_eq!(r.d.commands.len(), 2, "the radio took both");
    assert_eq!(r.d.dropped, 1, "and could not send the second answer");
    let got = r.received();
    assert!(!got.windows(freq.len()).any(|w| w == freq), "the client's answer is lost: {got:x?}");

    let mut r = Rig::enumerated();
    r.send(&[&poll[..], &read[..]].concat());
    r.run(r.now + 10_000_000);
    assert_eq!(r.d.dropped, 0);
    let got = r.received();
    assert_eq!(&got[..4], [0xfe, 0xfe, 0xe9, 0xa4], "the poll's answer first");
    assert_eq!(&got[got.len() - freq.len()..], freq, "then the client's");
    assert_eq!(r.host().stats.packets_out, 2, "one frame a packet");
}

#[test]
fn a_frame_nobody_answers_holds_the_next_only_for_the_timeout() {
    let mut r = Rig::enumerated();
    // To another address: the radio stays silent.
    r.send(&[0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd, 0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    let t0 = r.now;
    r.run(t0 + 30_000_000);
    assert_eq!(r.received(), [] as [u8; 0], "still waiting on the first");
    r.run(t0 + 60_000_000);
    assert_eq!(r.received().len(), 11, "the next went after 50 ms");
}


#[cfg(feature = "usb-cdc-aux")]
#[test]
fn the_second_cdc_function_opens_with_its_own_line_coding_and_inactive_keying_lines() {
    let mut r = Rig::enumerated_aux();
    let h = r.host();
    assert_eq!(h.phase, Phase::Running);
    assert_eq!((h.ep_out, h.ep_in, h.comm_if), (1, 2, 0));
    let b = h.aux.as_ref().unwrap();
    assert_eq!((b.ep_out, b.ep_in, b.comm_if), (4, 5, 2));
    assert_eq!((h.stats.resets, h.stats.stalls, h.stats.transfers), (1, 0, 9));
    assert_eq!(r.d.line_state, Some(1));
    assert_eq!(r.d.aux_line_state, Some(1), "DTR on, RTS off for B too");
    assert_eq!(r.d.aux_line_coding, r.d.line_coding);
    assert_eq!(r.d.aux_line_coding, [0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
    assert_eq!(&r.d.setups[7..], &[
        [0x21, 0x20, 0, 0, 2, 0, 7, 0],
        [0x21, 0x22, 1, 0, 2, 0, 0, 0],
    ]);
}

#[cfg(feature = "usb-cdc-aux")]
#[test]
fn both_ports_carry_distinct_streams_in_both_directions_without_cross_talk() {
    let mut r = Rig::enumerated_aux();
    // Includes CI-V delimiters, zeros and every other byte; B stays raw.
    let to_b: Vec<u8> = (0..=255).collect();
    let from_b: Vec<u8> = (0..=255).rev().chain(0..=127).collect();
    r.send_aux(&to_b);
    r.d.aux_reply.extend(&from_b);
    r.aux_write();
    let query = [0xfe, 0xfe, 0xa4, 0xe0, 0x16, 0x22, 0xfd];
    r.send(&query.repeat(20));
    r.run(r.now + 50_000_000);
    assert_eq!(r.d.aux_received, to_b);
    assert_eq!(r.received_aux(), from_b);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x16, 0x22, 0x00, 0xfd].repeat(20));
    assert_eq!(r.d.commands, vec![query.to_vec(); 20]);
    assert_eq!(r.d.dropped, 0);
    assert_eq!(r.host().stats.dropped_in, 0, "B data is retained");
    assert!(r.host().tx.is_empty());
    assert!(r.host().aux.as_ref().unwrap().tx.is_empty());
}

#[cfg(feature = "usb-cdc-aux")]
#[test]
fn back_pressure_on_b_in_and_out_does_not_hold_a_and_b_resumes_in_order() {
    let mut r = Rig::enumerated_aux();
    // B NAKs OUT and its host receive queue has less than one packet free.
    r.w16(0x74, PID_NAK);
    for _ in 0..RX_LEFT {
        assert!(r.host().aux.as_mut().unwrap().rx.push(0x77));
    }
    let to_b = [0x91; super::host::TX_BYTES];
    let from_b = [0xa7; 137];
    r.send_aux(&to_b);
    assert!(!r.host().aux.as_mut().unwrap().tx.push(0xff), "B TX is bounded");
    r.d.aux_reply.extend(from_b);
    r.aux_write();
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0, 0, 0x10, 0x14, 0, 0xfd]);
    assert!(r.d.aux_received.is_empty());
    assert_eq!(r.host().aux.as_ref().unwrap().tx.len(), to_b.len());
    assert_eq!(r.u.ctl.in_ready() & 16, 16, "B's IN packet is still committed");
    assert_eq!(r.u.next_event_ns(), None, "blocked queues do not poll");
    assert_eq!(r.received_aux(), [0x77; RX_LEFT]);
    r.w16(0x74, PID_BUF);
    r.run(r.now + 5_000_000);
    assert_eq!(r.d.aux_received, to_b);
    assert_eq!(r.received_aux(), from_b);
    assert!(r.host().aux.as_ref().unwrap().tx.is_empty());
    assert_eq!(r.received(), [] as [u8; 0]);
}

#[cfg(feature = "usb-cdc-aux")]
#[test]
fn each_ports_answer_and_timeout_release_only_its_own_pacing_hold() {
    let host = CdcHost::new().paced(0xfd, 50_000_000)
        .with_aux(CdcPort::new().paced(0xfd, 10_000_000));
    let mut r = Rig::enumerated_with(host);
    let query = [0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd];
    // A's first command goes unanswered. B's answer must not release A.
    r.send(&[&[0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd][..], &query].concat());
    r.send_aux(&[0x11, 0xfd, 0x22, 0xfd, 0x33, 0xfd]);
    let start = r.now;
    r.run(start + 2_000_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd]);
    r.d.aux_reply.extend([0x44, 0xfd]);
    r.aux_write();
    r.run(start + 2_500_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd], "B waits its own 1 ms gap");
    r.run(start + 4_000_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd, 0x22, 0xfd]);
    assert!(r.received().is_empty(), "B's answer did not release A");
    r.run(start + 12_000_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd, 0x22, 0xfd]);
    r.run(start + 16_000_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd, 0x22, 0xfd, 0x33, 0xfd]);
    assert!(r.d.aux_packets[2].0 - r.d.aux_packets[1].0 >= 10_000_000);
    r.run(start + 48_000_000);
    r.send_aux(&[0x55, 0xfd, 0x66, 0xfd]);
    r.run(start + 54_000_000);
    assert_eq!(r.received().len(), 11, "A resumes on its own 50 ms timeout");
    assert_eq!(r.d.aux_received, [0x11, 0xfd, 0x22, 0xfd, 0x33, 0xfd, 0x55, 0xfd],
        "A's answer did not release B");
    r.run(start + 60_000_000);
    assert_eq!(r.d.aux_received, [0x11, 0xfd, 0x22, 0xfd, 0x33, 0xfd, 0x55, 0xfd, 0x66, 0xfd]);
    assert_eq!(r.received_aux(), [0x44, 0xfd]);
}


#[cfg(feature = "usb-cdc-aux")]
#[test]
fn optional_class_request_stalls_do_not_try_to_open_a_missing_aux_port() {
    for dual in [false, true] {
        let h = if dual { CdcHost::new().with_aux(CdcPort::new()) } else { CdcHost::new() };
        let mut r = Rig::with(h);
        r.d.stall_line_state = true;
        r.start();
        r.run(300_000_000);
        assert_eq!(r.host().phase, Phase::Running);
        assert_eq!(r.host().stats.stalls, if dual { 2 } else { 1 });
        assert_eq!(r.d.line_state, None);
        assert_eq!(r.d.aux_line_state, None);
        assert_eq!(r.d.setups.iter().filter(|s| s[1] == 0x22).count(), if dual { 2 } else { 1 });
    }
}

// A driver must abandon its software transfers on VBUS loss or bus reset,
// just as it closes its CDC functions. History and radio settings survive.
#[cfg(feature = "usb-hotplug")]
impl Rig {
    fn driver_disconnect(&mut self) {
        self.d.configured = false;
        self.d.line_state = None;
        self.d.aux_line_state = None;
        self.d.ctl_out.clear();
        self.d.ctl_write = None;
        self.d.frame.clear();
        self.d.reply.clear();
        self.d.aux_reply.clear();
        self.d.inflight = false;
    }

    fn cable(&mut self, on: bool) {
        self.u.set_vbus(on);
        self.upd();
    }
}

#[cfg(feature = "usb-hotplug")]
#[test]
fn unplug_during_setup_and_rapid_replug_restart_enumeration() {
    let mut r = Rig::new();
    r.start();
    // Stop with a SETUP still awaiting the driver's VALID acknowledgement.
    while !r.u.ctl.valid() {
        if r.irqs.high(IRQ) { r.isr(); }
        r.now = r.u.next_event_ns().expect("enumeration has work");
        r.upd();
    }
    assert_eq!(r.host().stats.resets, 1);
    r.cable(false);
    assert_eq!(r.host().phase, Phase::Detached);
    assert!(!r.u.ctl.valid());
    assert_eq!(r.u.ctl.ctsq(), 0);
    assert_eq!(r.u.ctl.usbaddr, 0);
    assert_eq!(r.u.ctl.intsts0() & (VBINT | VBSTS | CTRT | VALID), VBINT);
    // Both edges before the scheduled host step must still restart it.
    r.cable(true);
    let start = r.now;
    r.run(start + 90_000_000);
    assert!(!r.host().running(), "fresh attach debounce is mandatory");
    r.run(start + 200_000_000);
    assert!(r.host().running());
    assert!(r.d.configured);
    assert_eq!(r.host().stats.resets, 2);
    assert_eq!(r.host().stats.stalls, 0);
    r.send(&[0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd]);
    r.run(r.now + 5_000_000);
    assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0, 0, 0x10, 0x14, 0, 0xfd]);
}

#[cfg(all(feature = "usb-hotplug", feature = "usb-cdc-aux"))]
#[test]
fn cable_loss_abandons_both_streams_and_pending_answers_then_reopens_them() {
    // Five-second holds cannot accidentally expire during re-enumeration.
    let h = CdcHost::new().paced(0xfd, 5_000_000_000)
        .with_aux(CdcPort::new().paced(0xfd, 5_000_000_000));
    let mut r = Rig::enumerated_with(h);
    let query = [0xfe, 0xfe, 0xa4, 0xe0, 0x03, 0xfd];
    let long = [0xfe, 0xfe, 0xa4, 0xe0, 0x1a, 0x00, 0xfd];
    for _ in 0..2 {
        assert!(r.host().running());
        assert!(r.d.configured, "CDC functions visible to the driver");
        r.send(&long);
        r.send(&query); // queued behind the unanswered long command
        r.send_aux(&[0x11, 0xfd, 0x22, 0xfd]);
        r.d.aux_reply.extend([0x77; 130]);
        r.aux_write();
        let until = r.now + 2_000_000;
        while !r.d.inflight || r.d.reply.is_empty() {
            assert!(r.now < until);
            r.run(r.now + HOST_LATENCY_NS);
        }
        assert!(!r.host().tx.is_empty());
        assert!(!r.host().aux.as_ref().unwrap().tx.is_empty());
        r.bulk_write();
        r.aux_write();
        assert_ne!(r.u.ctl.in_ready(), 0, "IN data is still committed at cable loss");
        // Leave committed IN data, queued driver replies, and unread RX
        // data on both sides of the cable at the moment it is removed.
        r.host().rx.push(0x99);
        r.host().aux.as_mut().unwrap().rx.push(0x88);
        r.cable(false);
        assert_eq!(r.host().phase, Phase::Detached);
        assert_eq!(r.host().stats.configured_ns, None);
        assert_eq!(r.u.ctl.in_ready(), 0);
        assert_eq!(r.u.ctl.brdysts | r.u.ctl.bempsts | r.u.ctl.nrdysts, 0);
        assert!(r.u.ctl.pipes.iter().all(|p| p.buf.len == 0 && p.count == 0 && p.ctr & PID == PID_NAK));
        assert!(r.host().tx.is_empty() && r.host().rx.is_empty());
        let b = r.host().aux.as_ref().unwrap();
        assert!(b.tx.is_empty() && b.rx.is_empty());
        assert_eq!((b.ep_out, b.ep_in), (0, 0));
        r.run(r.now + 1_000_000);
        assert!(!r.d.configured, "driver hides its CDC functions on VBUS loss");
        assert!(!r.d.inflight && r.d.reply.is_empty() && r.d.aux_reply.is_empty());
        r.cable(true);
        r.run(r.now + 200_000_000);
        assert!(r.host().running() && r.d.configured);
        // TX gate removed: cdc_line_state() is a pass-through now (Part 1).
        assert_eq!((r.d.line_state, r.d.aux_line_state), (Some(1), Some(1)));
        assert_eq!((r.host().ep_out, r.host().ep_in), (1, 2));
        let b = r.host().aux.as_ref().unwrap();
        assert_eq!((b.ep_out, b.ep_in, b.comm_if), (4, 5, 2));
        assert!(r.received().is_empty() && r.received_aux().is_empty(), "no old replies");
        let commands = r.d.commands.len();
        let bbytes = r.d.aux_received.len();
        r.send(&query);
        r.send_aux(&[0x33, 0xfd]);
        r.d.aux_reply.extend([0x44, 0xfd]);
        r.aux_write();
        r.run(r.now + 5_000_000);
        assert_eq!(r.d.commands.len(), commands + 1, "old A queue discarded; old pacing released");
        assert_eq!(&r.d.aux_received[bbytes..], [0x33, 0xfd], "old B queue discarded; old pacing released");
        assert_eq!(r.received(), [0xfe, 0xfe, 0xe0, 0xa4, 0x03, 0, 0, 0x10, 0x14, 0, 0xfd]);
        assert_eq!(r.received_aux(), [0x44, 0xfd]);
        // Start the next iteration without a live B hold.
        r.run(r.now + host::PACE_GAP_NS);
    }
    assert_eq!(r.host().stats.resets, 3);
    assert_eq!(r.host().stats.stalls, 0);
}


#[path = "../../../../tests/support/fuzz.rs"]
mod fuzz;

#[test]
fn fuzz_setup_cdc_tokens_fifo_registers_and_reset() {
    let mut f = fuzz::Fuzz(0x555342);
    let mut c = Ctl::new();
    let mut data = [0u8; 2048];
    let mut out = [0u8; 2048];
    let requests = [
        [0x80, 6, 0, 1, 0, 0, 18, 0],
        [0, 5, 127, 0, 0, 0, 0, 0],
        [0x21, 0x20, 0, 0, 0, 0, 7, 0],
        [0x21, 0x22, 3, 0, 0, 0, 0, 0],
        [0, 9, 1, 0, 0, 0, 0, 0],
        [0xa1, 0x21, 0, 0, 2, 0, 7, 0],
    ];
    for i in 0..fuzz::cases() {
        let now = i as u64 * 1_000_000;
        if i % 64 == 0 {
            c.bus_reset(now);
        }
        let b = f.mutate(&requests[i % requests.len()], 8);
        let mut setup = [0; 8];
        setup[..b.len()].copy_from_slice(&b);
        c.setup(setup);
        // Driver acknowledges SETUP and supplies arbitrary FIFO/pipe settings.
        c.write16(INTSTS0, !VALID, 0xffff);
        c.write16(DCPMAXP, f.next() as u16, 0xffff);
        c.write16(DCPCTR, PID_BUF, 0xffff);
        let len = f.next() % data.len();
        f.bytes(&mut data[..len]);
        let n = f.next() % out.len();
        for tok in [
            c.ctl_out(&data[..len]),
            c.ctl_in(&mut out[..n]),
            c.ctl_status(),
        ] {
            if let Tok::Ack(count) = tok {
                assert!(count <= DCP_CAP.max(n));
            }
        }
        let pipe = 1 + f.next() % 15;
        c.write16(PIPESEL, pipe as u16, 0xffff);
        for reg in [PIPECFG, PIPEBUF, PIPEMAXP, PIPEPERI] {
            c.write16(reg, f.next() as u16, 0xffff);
        }
        c.write16(PIPE1CTR + 2 * (pipe as u32 - 1), PID_BUF, 0xffff);
        let port = f.next() % 3;
        c.fifosel[port] = pipe as u16 | MBW32;
        for _ in 0..8 {
            c.port_write(port, 4, f.next() as u32);
        }
        c.port_ctr_write(port, BVAL);
        let ep = f.next() as u8;
        for tok in [c.bulk_out(ep, &data[..len]), c.bulk_in(ep, &mut out[..n])] {
            if let Tok::Ack(count) = tok {
                assert!(count <= len.max(n));
            }
        }
        for _ in 0..8 {
            c.port_read(port, 4);
        }
        for p in &c.pipes {
            assert!(p.buf.pos <= p.buf.len && p.buf.len <= BUF_CAP);
        }
        assert!(c.dcp_rx.len <= DCP_CAP && c.dcp_tx.len <= DCP_CAP);
        if i % 17 == 0 {
            c.detach();
        }
    }
    // A clean SETUP supersedes any incomplete transfer.
    c.bus_reset(100000000000);
    c.setup(requests[0]);
    assert!(c.valid());
    assert_eq!(c.ctsq(), 1);
    assert_eq!(c.dcp_rx.len + c.dcp_tx.len, 0);
}

#[test]
fn fuzz_cdc_fragmented_traffic_through_enumerated_controller() {
    let mut r = Rig::enumerated();
    let mut f = fuzz::Fuzz(0x434443535452);
    let read = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
    for i in 0..fuzz::cases() {
        let bytes = f.mutate(&read, 256);
        for b in bytes {
            r.host().tx.push(b);
        }
        r.host().tx.push(0xfd);
        r.u.kick();
        r.upd();
        r.run(r.now + 60_000_000);
        let received = r.received();
        assert!(received.len() <= host::RX_BYTES);
        assert!(r.host().tx.len() <= host::TX_BYTES);
        #[cfg(feature = "usb-cdc-aux")]
        {
            if let Some(aux) = r.host().aux.as_mut() {
                for _ in 0..32 {
                    aux.tx.push(f.next() as u8);
                }
            }
        }
        // The mock driver's observations are not part of the implementation.
        r.d.commands.clear();
        r.d.frame.clear();
        r.d.aux_received.clear();
        r.d.aux_packets.clear();
        if i % 64 == 0 {
            r.run(r.now + 100_000_000);
        }
    }
    r.run(r.now + 200_000_000);
    r.received();
    assert!(r.host().running());
}
