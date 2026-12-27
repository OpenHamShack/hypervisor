//! Main's SCI connected to the behavioural Front CPU, not the SCIF3 peer.
use crate::frontpanel::FrontPanel;
use hv_core::mmio::IrqSink;
use hv_core::vgic::Gic;
use rza1::fifo::Fifo;

pub const SCI_BASE: u32 = 0xe800_b800;
const BYTE_NS: u64 = 60_000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Sci {
    regs: [u8; 8],
    rx: Fifo<512>,
    frame: [u8; 64],
    len: usize,
    inside: bool,
    escape: bool,
    overflow: bool,
    byte_due: u64,
    pub panel: FrontPanel,
    pub frames: u64,
    pub lost: u64,
}
impl Sci {
    pub const fn new() -> Self {
        let mut regs = [0; 8];
        regs[4] = 0x84;
        Self {
            regs,
            rx: Fifo::new(),
            frame: [0; 64],
            len: 0,
            inside: false,
            escape: false,
            overflow: false,
            byte_due: 0,
            panel: FrontPanel::new(),
            frames: 0,
            lost: 0,
        }
    }
    fn irq(&self, gic: &mut Gic) {
        gic.set_level(351, self.regs[2] & 0x40 != 0 && self.regs[4] & 0x38 != 0);
        gic.set_level(352, self.regs[2] & 0x50 == 0x50 && self.regs[4] & 0x40 != 0);
        gic.set_level(353, self.regs[2] & 0x80 != 0 && self.regs[4] & 0x80 != 0);
    }
    fn send(&mut self, data: &[u8], now: u64) {
        let n = 2 + data
            .iter()
            .map(|b| if *b >= 0xfd { 2 } else { 1 })
            .sum::<usize>();
        if 512 - self.rx.len() < n {
            self.lost += 1;
            return;
        }
        if self.rx.is_empty() {
            self.byte_due = now.saturating_add(BYTE_NS);
        }
        self.rx.push(0xfe);
        for &b in data {
            if b >= 0xfd {
                self.rx.push(0xff);
                self.rx.push(b & 15);
            } else {
                self.rx.push(b);
            }
        }
        self.rx.push(0xfd);
    }
    fn report(&mut self, now: u64) {
        if let Some(report) = self.panel.report().copied() {
            let mut data = [0; 41];
            data[1..].copy_from_slice(&report);
            self.send(&data, now);
        }
    }
    fn receive(&mut self, b: u8, now: u64) {
        match b {
            0xfe => {
                self.inside = true;
                self.escape = false;
                self.overflow = false;
                self.len = 0;
            }
            _ if !self.inside => {}
            0xfd => {
                self.inside = false;
                if self.escape || self.overflow || self.len == 0 {
                    return;
                }
                self.frames += 1;
                if self.panel.profile().is_none() {
                    return;
                }
                match self.frame[0] {
                    0xf0 if self.len == 1 => self.send(&[0xf0], now),
                    0xf1 if self.len == 1 => self.report(now),
                    // Main's sign-on/configuration block requests a snapshot.
                    // Enter-loader requests are outside this behavioural
                    // model. Never acknowledge a firmware installation.
                    0 if self.len == 2 && self.frame[1] == 2 => {}
                    0 if self.len > 1 => self.report(now),
                    _ => {}
                }
            }
            0xff if !self.escape => self.escape = true,
            _ => {
                let value = if self.escape {
                    self.escape = false;
                    if !(0x0d..=0x0f).contains(&b) {
                        self.overflow = true;
                        return;
                    }
                    b + 0xf0
                } else {
                    b
                };
                if self.len < self.frame.len() {
                    self.frame[self.len] = value;
                    self.len += 1;
                } else {
                    self.overflow = true;
                }
            }
        }
    }
    pub fn run_due(&mut self, now: u64, gic: &mut Gic) {
        let before = self.panel.report().copied();
        if self.panel.step(now)
            && let (Some(before), Some(after)) = (before, self.panel.report().copied()) {
                // Normal panel traffic updates the changed register range.
                // Identity/status belong to the startup snapshot: resending
                // them with every key/touch can restart Main's input state.
                let first = (0..after.len()).find(|&i| before[i] != after[i]).unwrap();
                let last = (first..after.len())
                    .rfind(|&i| before[i] != after[i])
                    .unwrap();
                let mut data = [0; 41];
                data[0] = first as u8;
                data[1..last - first + 2].copy_from_slice(&after[first..=last]);
                self.send(&data[..last - first + 2], now);
            }
        if now >= self.byte_due && self.regs[4] & 0x40 == 0 && self.regs[2] & 0x10 != 0
            && let Some(b) = self.rx.pop() {
            self.regs[5] = b;
            self.regs[4] |= 0x40;
            self.byte_due = now.saturating_add(BYTE_NS);
        }
        self.irq(gic);
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        [
            self.panel.next_event_ns(),
            (!self.rx.is_empty() && self.regs[4] & 0x40 == 0 && self.regs[2] & 0x10 != 0)
                .then_some(self.byte_due),
        ]
        .into_iter()
        .flatten()
        .min()
    }
    pub fn read(&mut self, off: u32, now: u64, gic: &mut Gic) -> u32 {
        self.run_due(now, gic);
        let v = self.regs[off as usize];
        if off == 5 {
            self.regs[4] &= !0x40;
            self.irq(gic);
        }
        if off == 3 { 0 } else { v as u32 }
    }
    pub fn write(&mut self, off: u32, v: u8, now: u64, gic: &mut Gic) {
        self.run_due(now, gic);
        match off {
            3 => {
                self.regs[4] &= !0x80;
                self.irq(gic);
                if self.regs[2] & 0x20 != 0 {
                    self.receive(v, now);
                }
                self.regs[4] |= 0x84;
            }
            4 => self.regs[4] &= v | !0xf8,
            5 => {}
            _ => self.regs[off as usize] = v,
        }
        self.irq(gic);
    }
}
