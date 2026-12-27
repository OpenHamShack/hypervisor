//! Behavioural Front CPU (IC101); no RX instructions are executed.
//!
//! The family SCI framing is documented in ref/front-panel.md. The private
//! image supplies its register layout as a host profile, never as guest code.
//! No firmware key/version tables are compiled into this model.
use rza1::fifo::Fifo;

pub const REPORT_BYTES: usize = 40;
pub const PROFILE_BYTES: usize = 150;
pub const PROFILE_MAGIC: &[u8; 8] = b"IHVFP01\0";
pub const REPORT_NS: u64 = 100_000_000;
const ABSENT: u8 = 255;

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Profile {
    idle: [u8; REPORT_BYTES],
    keys: [(u8, u8); 41],
    encoders: [(u8, u8, u8); 5],
    pots: [u8; 6],
    touch: [u8; 4],
}
impl Profile {
    /// Private host data: magic, initial report, key (offset, mask) pairs,
    /// encoder (offset, packed width/counts) pairs, pot offsets, touch (tag, X, Y, down tag).
    /// Absent controls use offset 255. Coordinates/counters are big endian.
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != PROFILE_BYTES || &bytes[..8] != PROFILE_MAGIC {
            return None;
        }
        let mut p = Self {
            idle: [0; REPORT_BYTES],
            keys: [(ABSENT, 0); 41],
            encoders: [(ABSENT, 0, 0); 5],
            pots: [ABSENT; 6],
            touch: [ABSENT; 4],
        };
        p.idle.copy_from_slice(&bytes[8..48]);
        let mut used = [0u8; REPORT_BYTES];
        // Identity is the documented first twelve fields after register zero.
        used[1..13].fill(255);
        let mut reserve = |off: u8, width: u8, mask: u8| {
            let off = off as usize;
            if width == 0 || off + width as usize > REPORT_BYTES {
                return false;
            }
            for slot in &mut used[off..off + width as usize] {
                if *slot & mask != 0 {
                    return false;
                }
                *slot |= mask;
            }
            true
        };
        for (i, key) in p.keys.iter_mut().enumerate() {
            *key = (bytes[48 + i * 2], bytes[49 + i * 2]);
            if key.0 == ABSENT {
                if key.1 != 0 {
                    return None;
                }
                continue;
            }
            // POWER is direct; a profile cannot create a transmitter key.
            if i == 0
                || i == 1
                || !key.1.is_power_of_two()
                || !reserve(key.0, 1, key.1)
                || p.idle[key.0 as usize] & key.1 != 0
            {
                return None;
            }
        }
        for (i, enc) in p.encoders.iter_mut().enumerate() {
            let packed = bytes[131 + i * 2];
            *enc = (bytes[130 + i * 2], packed & 3, (packed >> 2) + 1);
            if enc.0 == ABSENT {
                if bytes[131 + i * 2] != 0 {
                    return None;
                }
                continue;
            }
            if !matches!(enc.1, 1 | 2) || !reserve(enc.0, enc.1, 255) {
                return None;
            }
        }
        p.pots.copy_from_slice(&bytes[140..146]);
        for &off in &p.pots {
            if off != ABSENT && !reserve(off, 1, 255) {
                return None;
            }
        }
        p.touch.copy_from_slice(&bytes[146..150]);
        let [tag, x, y, _] = p.touch;
        if tag == ABSENT {
            if p.touch != [ABSENT; 4] {
                return None;
            }
        } else if tag as usize >= REPORT_BYTES
            || p.idle[tag as usize] == p.touch[3]
            || !reserve(tag, 1, 255)
            || !reserve(x, 2, 255)
            || !reserve(y, 2, 255)
        {
            return None;
        }
        Some(p)
    }
    pub fn supports_key(&self, id: usize) -> bool {
        self.keys.get(id).is_some_and(|p| p.0 != ABSENT)
    }
    pub fn supports_encoder(&self, id: usize) -> bool {
        self.encoders.get(id).is_some_and(|p| p.0 != ABSENT)
    }
    pub fn supports_pot(&self, id: usize) -> bool {
        self.pots.get(id).is_some_and(|p| *p != ABSENT)
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FrontPanel {
    profile: Option<Profile>,
    report: [u8; REPORT_BYTES],
    target: [u8; REPORT_BYTES],
    // Level transitions are ordered, including a lift before Main's next scan.
    levels: Fifo<256>,
    debt: [i32; 5],
    due: Option<u64>,
    pub overflows: u64,
}
impl FrontPanel {
    pub const fn new() -> Self {
        Self {
            profile: None,
            report: [0; REPORT_BYTES],
            target: [0; REPORT_BYTES],
            levels: Fifo::new(),
            debt: [0; 5],
            due: None,
            overflows: 0,
        }
    }
    pub fn configure(&mut self, bytes: &[u8]) -> bool {
        let Some(p) = Profile::parse(bytes) else {
            return false;
        };
        *self = Self::new();
        self.report = p.idle;
        self.target = p.idle;
        self.profile = Some(p);
        true
    }
    pub fn profile(&self) -> Option<&Profile> {
        self.profile.as_ref()
    }
    pub fn snapshot_ready(&self) -> bool {
        self.levels.is_empty()
            && self.debt == [0; 5]
            && self.report == self.target
            && self.touching().is_none()
            && (0..41).all(|id| !self.key_down(id))
    }
    pub fn key_down(&self, id: usize) -> bool {
        self.profile
            .as_ref()
            .filter(|p| p.supports_key(id))
            .is_some_and(|p| self.target[p.keys[id].0 as usize] & p.keys[id].1 != 0)
    }
    fn wake(&mut self, now: u64) {
        self.due.get_or_insert(now);
    }
    pub fn key(&mut self, now: u64, id: usize, down: bool) {
        let Some(p) = self.profile.as_ref().filter(|p| p.supports_key(id)) else {
            return;
        };
        // No bypass around the shared guard, even for direct model callers.
        if down
            && !tx_guard::panel(
                "key",
                &[crate::fpctl::TABLES.keys[id], "1"],
                Some(crate::fpctl::TABLES.keys[id]),
            )
        {
            return;
        }
        let (off, mask) = p.keys[id];
        let old = self.target[off as usize];
        let new = if down { old | mask } else { old & !mask };
        if old == new {
            return;
        }
        self.target[off as usize] = new;
        self.enqueue(&[off, new]);
        self.wake(now);
    }
    fn enqueue(&mut self, bytes: &[u8]) {
        if 256 - self.levels.len() < bytes.len() {
            self.overflows += 1;
            return;
        }
        for &b in bytes {
            self.levels.push(b);
        }
    }
    pub fn turn(&mut self, now: u64, id: usize, steps: i32) {
        if self
            .profile
            .as_ref()
            .is_some_and(|p| p.supports_encoder(id))
        {
            let counts = self.profile.unwrap().encoders[id].2 as i32;
            self.debt[id] = self.debt[id].saturating_add(steps.saturating_mul(counts));
            self.wake(now);
        }
    }
    pub fn pot(&mut self, now: u64, id: usize, value: u8) {
        if let Some(p) = self.profile.as_ref().filter(|p| p.supports_pot(id)) {
            self.target[p.pots[id] as usize] = value;
            self.wake(now);
        }
    }
    pub fn pot_value(&self, id: usize) -> Option<u8> {
        let p = self.profile.as_ref().filter(|p| p.supports_pot(id))?;
        Some(self.target[p.pots[id] as usize])
    }
    pub fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
        let Some(p) = self.profile else {
            return;
        };
        let [tag, x, y, active] = p.touch;
        if tag == ABSENT {
            return;
        }
        let (t, xx, yy) = at.map_or(
            (
                p.idle[tag as usize],
                [p.idle[x as usize], p.idle[x as usize + 1]],
                [p.idle[y as usize], p.idle[y as usize + 1]],
            ),
            |(xx, yy)| {
                (
                    active,
                    (xx.clamp(0, 799) as u16).to_be_bytes(),
                    (yy.clamp(0, 479) as u16).to_be_bytes(),
                )
            },
        );
        if self.target[tag as usize] == t
            && self.target[x as usize..x as usize + 2] == xx
            && self.target[y as usize..y as usize + 2] == yy
        {
            return;
        }
        self.target[tag as usize] = t;
        self.target[x as usize..x as usize + 2].copy_from_slice(&xx);
        self.target[y as usize..y as usize + 2].copy_from_slice(&yy);
        // 255 marks a five-byte touch transition; register offsets stop at 39.
        self.enqueue(&[ABSENT, t, xx[0], xx[1], yy[0], yy[1]]);
        self.wake(now);
    }
    pub fn touching(&self) -> Option<(u16, u16)> {
        let p = self.profile?;
        let [tag, x, y, active] = p.touch;
        if tag == ABSENT || self.target[tag as usize] != active {
            return None;
        }
        Some((
            u16::from_be_bytes([self.target[x as usize], self.target[x as usize + 1]]),
            u16::from_be_bytes([self.target[y as usize], self.target[y as usize + 1]]),
        ))
    }
    pub fn supports_touch(&self) -> bool {
        self.profile.is_some_and(|p| p.touch[0] != ABSENT)
    }
    pub fn report(&self) -> Option<&[u8; REPORT_BYTES]> {
        self.profile.as_ref().map(|_| &self.report)
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        self.due
    }
    pub fn step(&mut self, now: u64) -> bool {
        if !self.due.is_some_and(|t| t <= now) {
            return false;
        }
        let Some(p) = self.profile else {
            self.due = None;
            return false;
        };
        let before = self.report;
        if let Some(off) = self.levels.pop() {
            if off == ABSENT {
                let [tag, x, y, _] = p.touch;
                self.report[tag as usize] = self.levels.pop().unwrap();
                for off in [x, x + 1, y, y + 1] {
                    self.report[off as usize] = self.levels.pop().unwrap();
                }
            } else {
                self.report[off as usize] = self.levels.pop().unwrap();
            }
        } else {
            // Reconcile final levels after bounded ingress overflow.
            self.report = self.target;
        }
        for (id, &(off, width, _)) in p.encoders.iter().enumerate() {
            if off == ABSENT {
                continue;
            }
            let off = off as usize;
            let delta = self.debt[id].clamp(
                if width == 2 { -100 } else { -1 },
                if width == 2 { 100 } else { 1 },
            );
            self.debt[id] -= delta;
            let v = if width == 2 {
                u16::from_be_bytes([before[off], before[off + 1]])
            } else {
                before[off] as u16
            };
            let next = v.wrapping_add(delta as u16).to_be_bytes();
            if width == 2 {
                self.report[off..off + 2].copy_from_slice(&next);
            } else {
                self.report[off] = next[1];
            }
            self.target[off..off + width as usize]
                .copy_from_slice(&self.report[off..off + width as usize]);
        }
        for &off in &p.pots {
            if off != ABSENT {
                self.report[off as usize] = self.target[off as usize];
            }
        }
        self.due = if !self.levels.is_empty() || self.debt != [0; 5] || self.report != self.target {
            Some(now.saturating_add(REPORT_NS))
        } else {
            None
        };
        // Reserve one scan interval even after the final report.
        if before != self.report {
            self.due = Some(now.saturating_add(REPORT_NS));
        }
        before != self.report
    }
}
