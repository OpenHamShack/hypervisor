//! Main's SCI to the Front CPU. On the PC (pchost) the far end is the
//! Front CPU's own program running on frontcpu.rs; on the Pi build it is
//! the behavioural imitation in frontpanel.rs, which needs a private
//! register-layout profile to say anything at all.
use crate::frontpanel::FrontPanel;
use parts::fpctl::Kind;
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
    /// The real Front CPU, when Main's flash carries its program.
    #[cfg(feature = "pchost")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub link: Option<std::boxed::Box<crate::frontcpu::Link>>,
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
            #[cfg(feature = "pchost")]
            link: None,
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
        #[cfg(feature = "pchost")]
        if let Some(link) = self.link.as_mut() {
            link.run(now);
            if self.regs[4] & 0x40 == 0 && self.regs[2] & 0x10 != 0
                && let Some(b) = link.to_main(now)
            {
                self.regs[5] = b;
                self.regs[4] |= 0x40;
            }
            self.irq(gic);
            return;
        }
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
        #[cfg(feature = "pchost")]
        if let Some(link) = self.link.as_ref() {
            return Some(link.next_event_ns(self.regs[4] & 0x40 == 0 && self.regs[2] & 0x10 != 0));
        }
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
                    #[cfg(feature = "pchost")]
                    if let Some(link) = self.link.as_mut() {
                        link.from_main(now, v);
                        self.regs[4] |= 0x84;
                        self.irq(gic);
                        return;
                    }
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

/// The front-panel controls, whichever Front CPU is on the far end. The
/// real one decides for itself what a key means; this only moves its pins.
impl Sci {
    pub fn supports(&self, kind: Kind, id: usize) -> bool {
        #[cfg(feature = "pchost")]
        if let Some(link) = &self.link {
            return match kind {
                Kind::Key => link.cpu().supports_key(id),
                Kind::Encoder => id < 5,
                Kind::Pot => id < 6,
            };
        }
        self.panel.profile().is_some_and(|p| match kind {
            Kind::Key => p.supports_key(id),
            Kind::Encoder => p.supports_encoder(id),
            Kind::Pot => p.supports_pot(id),
        })
    }
    /// The real program reads IC251 itself (uc6528.rs); the behavioural
    /// model only knows touch from its profile.
    pub fn supports_touch(&self) -> bool {
        #[cfg(feature = "pchost")]
        if self.link.is_some() {
            return true;
        }
        self.panel.supports_touch()
    }
    pub fn key(&mut self, now: u64, id: usize, down: bool) {
        #[cfg(feature = "pchost")]
        if let Some(link) = &mut self.link {
            // The same shared guard the behavioural model applies.
            if down
                && !tx_guard::panel(
                    "key",
                    &[crate::fpctl::TABLES.keys[id], "1"],
                    Some(crate::fpctl::TABLES.keys[id]),
                )
            {
                return;
            }
            link.run(now);
            return link.cpu_mut().key(now, id, down);
        }
        self.panel.key(now, id, down)
    }
    pub fn key_down(&self, id: usize) -> bool {
        #[cfg(feature = "pchost")]
        if let Some(link) = &self.link {
            return link.cpu().key_down(id);
        }
        self.panel.key_down(id)
    }
    pub fn turn(&mut self, now: u64, id: usize, steps: i32) {
        #[cfg(feature = "pchost")]
        if let Some(link) = &mut self.link {
            link.run(now);
            return link.cpu_mut().turn(now, id, steps);
        }
        self.panel.turn(now, id, steps)
    }
    pub fn pot(&mut self, now: u64, id: usize, value: u8) {
        #[cfg(feature = "pchost")]
        if let Some(link) = &mut self.link {
            link.run(now);
            return link.cpu_mut().pot(now, id, value);
        }
        self.panel.pot(now, id, value)
    }
    pub fn pot_value(&self, id: usize) -> Option<u8> {
        #[cfg(feature = "pchost")]
        if let Some(link) = &self.link {
            return link.cpu().pot_value(id);
        }
        self.panel.pot_value(id)
    }
    pub fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
        #[cfg(feature = "pchost")]
        if let Some(link) = &mut self.link {
            link.run(now);
            return link.cpu_mut().touch(now, at);
        }
        self.panel.touch(now, at)
    }
    pub fn touching(&self) -> Option<(u16, u16)> {
        #[cfg(feature = "pchost")]
        if let Some(link) = &self.link {
            return link.cpu().touching();
        }
        self.panel.touching()
    }
    #[cfg(feature = "snapshot")]
    pub fn snapshot_ready(&self) -> bool {
        #[cfg(feature = "pchost")]
        if self.link.is_some() {
            return false;
        }
        self.panel.snapshot_ready()
    }
}
