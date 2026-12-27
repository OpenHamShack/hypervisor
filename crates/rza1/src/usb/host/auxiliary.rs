//! Optional second CDC function. Only the IC-705 enables this feature,
//! keeping the other radios' USB layout and single-port host unchanged.
use super::{CdcHost, Ctl, Fifo, HOST_LATENCY_NS, PACE_GAP_NS, RX_BYTES, Stats, TX_BYTES, Tok};

pub(super) const LINE_CODING: u8 = 8;
const LINE_STATE: u8 = 9;

/// Port B's endpoints, byte queues and independent message pacing.
/// Without message framing it sends at most one packet per host step;
/// arbitrary RTTY, DV or GPS bytes need no CI-V framing.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct CdcPort {
    pub ep_out: u8,
    pub ep_in: u8,
    pub comm_if: u16,
    pub tx: Fifo<TX_BYTES>,
    pub rx: Fifo<RX_BYTES>,
    pace: Option<(u8, u64)>,
    awaiting: Option<u64>,
    next_ok: u64,
}

impl Default for CdcPort {
    fn default() -> Self {
        Self::new()
    }
}

impl CdcPort {
    pub const fn new() -> Self {
        Self { ep_out: 0, ep_in: 0, comm_if: 0, tx: Fifo::new(), rx: Fifo::new(), pace: None, awaiting: None, next_ok: 0 }
    }

    #[cfg(feature = "usb-hotplug")]
    pub(super) fn disconnect(&mut self) {
        let pace = self.pace;
        *self = Self::new();
        self.pace = pace;
    }

    /// Message pacing for B alone; the same rules as `CdcHost::paced`.
    pub const fn paced(mut self, end: u8, timeout_ns: u64) -> Self {
        self.pace = Some((end, timeout_ns));
        self
    }

    fn run(&mut self, c: &mut Ctl, now: u64, stats: &mut Stats) -> Option<u64> {
        let mut moved = false;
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
                stats.packets_out += 1;
                stats.bytes_out += k as u64;
                moved = true;
            }
        }
        let ready = c.in_ready();
        for n in 1..16 {
            if ready & (1 << n) == 0 {
                continue;
            }
            if c.pipe_ep(n) != self.ep_in {
                continue;
            }
            let mut pkt = [0u8; 64];
            let mxps = c.pipes[n].mxps().min(64);
            if RX_BYTES - self.rx.len() < mxps {
                // No room: retain the plane until the board takes bytes
                // and kicks the host. Other endpoints keep running.
                continue;
            }
            if let Tok::Ack(k) = c.pipe_in(n, &mut pkt) {
                moved = true;
                for &b in &pkt[..k] {
                    self.rx.push(b);
                }
                if self.pace.is_some_and(|p| pkt[..k].contains(&p.0)) {
                    self.awaiting = None;
                    self.next_ok = now + PACE_GAP_NS;
                }
                stats.packets_in += 1;
                stats.bytes_in += k as u64;
            }
        }
        // Asked back for the end of a hold only while a message waits.
        // (Not while the device NAKs: its re-arming is a register write,
        // which brings the host back without a timer.)
        let held = if self.tx.is_empty() {
            None
        } else {
            match self.awaiting {
                Some(t) if now < t => Some(t),
                _ => (now < self.next_ok).then_some(self.next_ok),
            }
        };
        let soon = moved.then_some(now + HOST_LATENCY_NS);
        earlier(soon, held)
    }
}

/// Earliest independent deadline, without polling a blocked port.
pub(super) fn earlier(a: Option<u64>, b: Option<u64>) -> Option<u64> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

impl CdcHost {
    /// Open the next CDC function as a separate stream when present.
    /// Opt-in preserves enumeration for existing single-port users.
    // Stats retains its original layout and totals both open streams.
    pub const fn with_aux(mut self, port: CdcPort) -> Self {
        self.aux = Some(port);
        self
    }

    pub(super) fn aux_request(&self, r: u8) -> ([u8; 8], usize, [u8; 8]) {
        let i = self.aux.as_ref().unwrap().comm_if;
        let mut out = [0; 8];
        match r {
            LINE_CODING => {
                out[..7].copy_from_slice(&[0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
                ([0x21, 0x20, 0, 0, i as u8, (i >> 8) as u8, 7, 0], 7, out)
            }
            _ => {
                debug_assert_eq!(r, LINE_STATE);
                // both keying lines inactive, as on A. RTS stays off.
                ([0x21, 0x22, tx_guard::cdc_line_state(1) as u8, 0, i as u8, (i >> 8) as u8, 0, 0], 0, out)
            }
        }
    }

    // A was parsed by the original host. Find the next complete CDC data
    // interface; endpoints cannot leak across interface boundaries.
    pub(super) fn parse_aux_config(&mut self, d: &[u8]) {
        let mut i = 0;
        let mut last_comm = None;
        let mut in_data = false;
        let (mut out, mut inn) = (0, 0);
        let mut found = 0;
        let Some(p) = self.aux.as_mut() else { return };
        p.ep_out = 0;
        p.ep_in = 0;
        while i + 2 <= d.len() {
            let len = d[i] as usize;
            if len < 2 || i + len > d.len() {
                break;
            }
            match d[i + 1] {
                4 if len >= 9 => {
                    let class = d[i + 5];
                    in_data = class == 0x0a && last_comm.is_some();
                    out = 0;
                    inn = 0;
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
                    if out != 0 && inn != 0 {
                        if found == 1 {
                            p.ep_out = out;
                            p.ep_in = inn;
                            p.comm_if = last_comm.unwrap();
                            break;
                        }
                        found += 1;
                        in_data = false;
                    }
                }
                _ => {}
            }
            i += len;
        }
    }

    pub(super) fn run_aux(&mut self, c: &mut Ctl, now: u64) -> Option<u64> {
        let p = self.aux.as_mut()?;
        if p.ep_out == 0 || p.ep_in == 0 {
            return None;
        }
        p.run(c, now, &mut self.stats)
    }
}
